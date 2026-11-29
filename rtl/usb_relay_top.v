// usb_relay_top.v  -  Lattice ECP5 wrapper around usb_relay_core.
//
// Everything that depends on the board is in this file and in the .lpf constraints:
// pins, clock source, reset polarity.  Nothing else needs to change.
//
// Clocking assumed here:
//   clk_in      60 MHz reference into the FPGA
//   PLL         -> clk60 (ULPI clock, 60 MHz), clk_fast (240 MHz line sampling clock) and
//               clk60_phy (60 MHz copy for the PHYs, phase adjustable)
//   *_ulpi_clk  the FPGA drives the 60 MHz ULPI clock to both PHYs (PHYs in ULPI
//               clock-input mode).  Set FORWARD_ULPI_CLK = 0 if the board feeds the same
//               60 MHz to FPGA and PHYs itself.
// Both PHYs must share this one 60 MHz clock.
//
// ULPI_CLK_PHASE moves the clock the PHYs see against the FPGA's own clk60, in steps of
// 45 degrees (2.08 ns); the value is how far the PHY clock LAGS.  6 (270 degrees) makes the
// PHY clock a quarter period EARLY, which gives the PHY's outputs more time to get through
// the FPGA's input logic.  The right value depends on the pins, the board and the PHY data
// sheet; docs/TECHNICAL.md section 9 shows the sum.

`default_nettype none

module usb_relay_top #(
    parameter HS_ENABLE            = 1,         // 0: never negotiate high speed
    parameter integer HS_CUSHION   = 2,         // high-speed wait before re-transmitting, in 60 MHz
                                                // clocks.  1 saves 16 bit times per round trip
    parameter FORWARD_ULPI_CLK     = 1,
    parameter integer ULPI_CLK_PHASE = 6,       // 0..7, x 45 degrees of lag
    parameter PHY_RESET_ACTIVE_LOW = 1,
    parameter [7:0] D_OTG_CTRL     = 8'h66      // device-side PHY: DrvVbus | DrvVbusExternal | pull-downs
) (
    input  wire       clk_in,

    // PHY facing the host (PC)
    inout  wire [7:0] h_ulpi_data,
    input  wire       h_ulpi_dir,
    input  wire       h_ulpi_nxt,
    output wire       h_ulpi_stp,
    output wire       h_ulpi_clk,
    output wire       h_ulpi_rst,

    // PHY facing the device (mouse)
    inout  wire [7:0] d_ulpi_data,
    input  wire       d_ulpi_dir,
    input  wire       d_ulpi_nxt,
    output wire       d_ulpi_stp,
    output wire       d_ulpi_clk,
    output wire       d_ulpi_rst,

    // status: {activity, high speed, relay running, device attached}
    output wire [3:0] led
);
    // ---- clocks -----------------------------------------------------------------
    wire clk_fast, clk60, clk60_phy, locked;

    (* FREQUENCY_PIN_CLKI="60" *)
    (* FREQUENCY_PIN_CLKOP="240" *)
    (* FREQUENCY_PIN_CLKOS="60" *)
    (* FREQUENCY_PIN_CLKOS2="60" *)
    (* ICP_CURRENT="12" *) (* LPF_RESISTOR="8" *) (* MFG_ENABLE_FILTEROPAMP="1" *) (* MFG_GMCREF_SEL="2" *)
    EHXPLLL #(
        .PLLRST_ENA("DISABLED"),
        .INTFB_WAKE("DISABLED"),
        .STDBY_ENABLE("DISABLED"),
        .DPHASE_SOURCE("DISABLED"),
        .OUTDIVIDER_MUXA("DIVA"),
        .OUTDIVIDER_MUXB("DIVB"),
        .OUTDIVIDER_MUXC("DIVC"),
        .OUTDIVIDER_MUXD("DIVD"),
        .CLKI_DIV(1),
        .CLKOP_ENABLE("ENABLED"),
        .CLKOP_DIV(2),              // 480 MHz VCO / 2 = 240 MHz
        .CLKOP_CPHASE(0),
        .CLKOP_FPHASE(0),
        .CLKOS_ENABLE("ENABLED"),
        .CLKOS_DIV(8),              // 480 MHz VCO / 8 = 60 MHz
        .CLKOS_CPHASE(0),
        .CLKOS_FPHASE(0),
        .CLKOS2_ENABLE("ENABLED"),
        .CLKOS2_DIV(8),             // 60 MHz again, for the PHYs
        .CLKOS2_CPHASE(ULPI_CLK_PHASE),
        .CLKOS2_FPHASE(0),
        .FEEDBK_PATH("CLKOP"),
        .CLKFB_DIV(4)
    ) u_pll (
        .RST(1'b0),
        .STDBY(1'b0),
        .CLKI(clk_in),
        .CLKOP(clk_fast),
        .CLKOS(clk60),
        .CLKOS2(clk60_phy),
        .CLKFB(clk_fast),
        .CLKINTFB(),
        .PHASESEL0(1'b0),
        .PHASESEL1(1'b0),
        .PHASEDIR(1'b1),
        .PHASESTEP(1'b1),
        .PHASELOADREG(1'b1),
        .PLLWAKESYNC(1'b0),
        .ENCLKOP(1'b0),
        .LOCK(locked)
    );

    // ---- resets: held until the PLL has been locked for a while -------------------
    reg [1:0]  lock_s = 2'b00;
    reg [15:0] por    = 16'd0;
    reg        rst60  = 1'b1;
    always @(posedge clk60) begin
        lock_s <= {lock_s[0], locked};
        if (!lock_s[1]) begin
            por   <= 16'd0;
            rst60 <= 1'b1;
        end else if (!por[15]) begin
            por   <= por + 16'd1;
        end else begin
            rst60 <= 1'b0;
        end
    end

    reg [1:0] rstf_s = 2'b11;
    always @(posedge clk_fast)
        rstf_s <= {rstf_s[0], rst60};
    wire rst_fast = rstf_s[1];

    // ---- core -------------------------------------------------------------------
    wire [7:0] h_o, h_oe, d_o, d_oe;
    wire       phy_rst;
    wire       st_attached, st_running, st_low_speed, st_high_speed;
    wire [1:0] st_dir;

    usb_relay_core #(
        .FAST_MULT(4),
        .HS_ENABLE(HS_ENABLE),
        .HS_CUSHION(HS_CUSHION),
        .D_OTG_CTRL(D_OTG_CTRL)
    ) u_core (
        .clk60(clk60), .rst60(rst60), .clk_fast(clk_fast), .rst_fast(rst_fast),
        .h_data_i(h_ulpi_data), .h_data_o(h_o), .h_data_oe(h_oe),
        .h_dir(h_ulpi_dir), .h_nxt(h_ulpi_nxt), .h_stp(h_ulpi_stp),
        .d_data_i(d_ulpi_data), .d_data_o(d_o), .d_data_oe(d_oe),
        .d_dir(d_ulpi_dir), .d_nxt(d_ulpi_nxt), .d_stp(d_ulpi_stp),
        .phy_rst(phy_rst),
        .st_attached(st_attached), .st_running(st_running), .st_low_speed(st_low_speed),
        .st_high_speed(st_high_speed), .st_dev_hs(),
        .st_dir(st_dir), .st_ctrl(), .st_drop_down(), .st_drop_up()
    );

    // ---- pins -------------------------------------------------------------------
    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : g_data
            assign h_ulpi_data[i] = h_oe[i] ? h_o[i] : 1'bz;
            assign d_ulpi_data[i] = d_oe[i] ? d_o[i] : 1'bz;
        end
    endgenerate

    assign h_ulpi_rst = PHY_RESET_ACTIVE_LOW ? ~phy_rst : phy_rst;
    assign d_ulpi_rst = PHY_RESET_ACTIVE_LOW ? ~phy_rst : phy_rst;

    generate
        if (FORWARD_ULPI_CLK) begin : g_clk_fwd
            // Clock forwarded through an output DDR cell, so it leaves the FPGA with a
            // known delay, from the phase-adjustable PLL output.
            ODDRX1F u_hclk (.SCLK(clk60_phy), .RST(1'b0), .D0(1'b1), .D1(1'b0), .Q(h_ulpi_clk));
            ODDRX1F u_dclk (.SCLK(clk60_phy), .RST(1'b0), .D0(1'b1), .D1(1'b0), .Q(d_ulpi_clk));
        end else begin : g_clk_ext
            assign h_ulpi_clk = 1'bz;
            assign d_ulpi_clk = 1'bz;
        end
    endgenerate

    // stretch full/low-speed activity so it is visible on an LED
    reg [21:0] blink = 22'd0;
    reg [1:0]  dir_s0 = 2'b00, dir_s1 = 2'b00;
    always @(posedge clk60) begin
        dir_s0 <= st_dir;
        dir_s1 <= dir_s0;
        if (|dir_s1)        blink <= {22{1'b1}};
        else if (|blink)    blink <= blink - 22'd1;
    end

    assign led = {|blink, st_high_speed, st_running, st_attached};
endmodule

`default_nettype wire
