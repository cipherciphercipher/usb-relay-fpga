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
// 45 degrees (2.08 ns); the value is how far the PHY clock LAGS.  The right value depends on
// the pins, the board, the PHY and how the design was placed, and has to be found on the
// board: docs/TECHNICAL.md section 10 has the measurement for the Cynthion r1.4 (0 there;
// the estimate this default of 6 came from turned out wrong, see that section).

`default_nettype none

module usb_relay_top #(
    parameter HS_ENABLE            = 1,         // 0: never negotiate high speed
    parameter integer HS_WAIT      = 0,         // extra 60 MHz clocks before a high-speed packet is
                                                // re-transmitted.  0 = none: it goes out on the
                                                // clock edge it arrives
    parameter FORWARD_ULPI_CLK     = 1,
    parameter integer ULPI_CLK_PHASE = 6,       // 0..7, x 45 degrees of lag
    parameter PHY_RESET_ACTIVE_LOW = 1,
    parameter CTRL_FLOW            = 0,         // control link: 1 = use RTS/CTS
    parameter [7:0] D_OTG_CTRL     = 8'h66,     // device-side PHY: DrvVbus | DrvVbusExternal | pull-downs
    parameter SWAP_DPDM            = 0          // 1: the board crosses D+ and D- between the PHYs
                                                // and the connectors (USB3343 register 0x39)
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

`ifdef CTRL_UART
    // control link to the second PC (rtl/ctrl_link.v).  Only in builds made with
    // CTRL_UART defined (syn/build.py --ctrl); without it the relay has no command
    // source and changes nothing.
`ifdef CTRL_USB
    // ... as a USB serial port on a third PHY (rtl/usbdev/, syn/build.py --usb-port):
    // a plain USB cable to the second PC, no serial module
    inout  wire [7:0] c_ulpi_data,
    input  wire       c_ulpi_dir,
    input  wire       c_ulpi_nxt,
    output wire       c_ulpi_stp,
    output wire       c_ulpi_clk,
    output wire       c_ulpi_rst,
`else
    // ... as a CH343 serial module
    input  wire       uart_rx,
    output wire       uart_tx,
    input  wire       uart_cts_n,
    output wire       uart_rts_n,
`endif
`endif

    // status: {fault, activity, high speed, relay running, device attached}
    // fault: a high-speed packet was not passed on whole (dropped, or ended as an error
    // because the relay ran dry) at some point since reset.  It stays on.
`ifdef DEBUG_LEDS
    output wire [9:0] dbg,              // {device D+, D-, host D+, D-, port controller state}
    output wire [5:0] dbg_health,       // since reset: {packet lost host->device, device->host,
                                        // bad packets >= 1, >= 16, repeated data >= 1, >= 16}
`endif
    output wire [4:0] led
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
    wire [7:0] st_drop_down, st_drop_up;

    wire [100:0] a_cmd;             // adding input: commands in, status out
    wire [191:0] p_ep_table;        // the parser's endpoint table, for the control link
    wire [29:0] a_stat;
    // for the report stream to the PC (app_stream.v, inside the control link)
    wire [52:0] x_ev;
    wire [7:0]  x_data, p_rpt_data;
    wire        p_rpt_byte, p_rpt_end, p_rpt_ok, p_desc_valid;
    wire [5:0]  p_rpt_idx;
    wire [1:0]  p_rpt_kind;
    wire [2:0]  p_rpt_slot;
    wire [53:0] p_mouse_map;
    wire [39:0] p_stats;

    usb_relay_core #(
        .FAST_MULT(4),
        .HS_ENABLE(HS_ENABLE),
        .HS_WAIT(HS_WAIT),
        .D_OTG_CTRL(D_OTG_CTRL),
        .SWAP_DPDM(SWAP_DPDM)
    ) u_core (
        .clk60(clk60), .rst60(rst60), .clk_fast(clk_fast), .rst_fast(rst_fast),
        .h_data_i(h_ulpi_data), .h_data_o(h_o), .h_data_oe(h_oe),
        .h_dir(h_ulpi_dir), .h_nxt(h_ulpi_nxt), .h_stp(h_ulpi_stp),
        .d_data_i(d_ulpi_data), .d_data_o(d_o), .d_data_oe(d_oe),
        .d_dir(d_ulpi_dir), .d_nxt(d_ulpi_nxt), .d_stp(d_ulpi_stp),
        .phy_rst(phy_rst),
        .st_attached(st_attached), .st_running(st_running), .st_low_speed(st_low_speed),
        .st_high_speed(st_high_speed), .st_dev_hs(),
`ifdef DEBUG_LEDS
        .st_ctrl(dbg[5:0]), .st_lines(dbg[9:6]),
`else
        .st_ctrl(),
`endif
        .st_dir(st_dir), .st_drop_down(st_drop_down), .st_drop_up(st_drop_up),
        .p_ep_table(p_ep_table),
        .p_rpt_byte(p_rpt_byte), .p_rpt_data(p_rpt_data), .p_rpt_idx(p_rpt_idx),
        .p_rpt_kind(p_rpt_kind), .p_rpt_slot(p_rpt_slot), .p_rpt_end(p_rpt_end), .p_rpt_ok(p_rpt_ok),
        .p_desc_valid(p_desc_valid), .p_mouse_map(p_mouse_map), .p_stats(p_stats),
        .a_cmd(a_cmd), .a_stat(a_stat), .x_ev(x_ev), .x_data(x_data)
    );

    // ---- adding input: where the commands come from ----------------------------------
`ifdef CTRL_UART
`ifdef APP_STREAM
    localparam CTRL_STREAM = 1;     // with the app0 lane (syn/build.py --stream)
`else
    localparam CTRL_STREAM = 0;
`endif
`ifdef NO_MEDIUS
    localparam CTRL_MEDIUS = 0;     // MAKCU text only (syn/build.py --no-medius)
`else
    localparam CTRL_MEDIUS = 1;
`endif
`ifdef CTRL_USB
    // The command port: a full-speed USB serial device (CDC-ACM) on its own PHY.  It
    // runs on clk60 like the control link, so the byte streams join directly.
    wire [7:0] c_o, c_oe, cu_rx_data, cu_tx_data;
    wire       cu_rx_valid, cu_rx_ready, cu_tx_valid, cu_tx_ready, c_rst_n;
    usb_debug_device #(.SWAP_DPDM(SWAP_DPDM), .VENDOR_IF(0)) u_cmdport (
        .clk(clk60), .reset_n(~rst60),
        .ulpi_data_i(c_ulpi_data), .ulpi_data_o(c_o), .ulpi_data_oe(c_oe),
        .ulpi_dir(c_ulpi_dir), .ulpi_nxt(c_ulpi_nxt), .ulpi_stp(c_ulpi_stp),
        .phy_reset_n(c_rst_n), .ready(), .serial_active(),
        .debug_in0(32'd0), .debug_in1(32'd0), .debug_in2(32'd0), .debug_in3(32'd0),
        .debug_in4(32'd0), .debug_in5(32'd0), .debug_in6(32'd0), .debug_in7(32'd0),
        .debug_scratch(),
        .line_state(), .ep0_state(), .configured(), .dev_addr(),
        .rx_packets(), .tx_packets(), .error_count(),
        .cdc_rx_valid(cu_rx_valid), .cdc_rx_data(cu_rx_data), .cdc_rx_ready(cu_rx_ready),
        .cdc_tx_valid(cu_tx_valid), .cdc_tx_data(cu_tx_data), .cdc_tx_ready(cu_tx_ready)
    );
    assign c_ulpi_rst = PHY_RESET_ACTIVE_LOW ? c_rst_n : ~c_rst_n;
`endif
    ctrl_link #(.CLK_HZ(60000000), .FLOW(CTRL_FLOW), .STREAM(CTRL_STREAM),
                .MEDIUS(CTRL_MEDIUS)) u_ctrl (
        .clk(clk60), .rst(rst60),
`ifdef CTRL_USB
        .usb_rx_data(cu_rx_data), .usb_rx_valid(cu_rx_valid), .usb_rx_ready(cu_rx_ready),
        .usb_tx_data(cu_tx_data), .usb_tx_valid(cu_tx_valid), .usb_tx_ready(cu_tx_ready),
`else
        .uart_rx(uart_rx), .uart_tx(uart_tx), .uart_cts_n(uart_cts_n), .uart_rts_n(uart_rts_n),
`endif
        .dev_attached(st_attached), .ep_table(p_ep_table), .a_cmd(a_cmd), .a_stat(a_stat),
        .hs(st_high_speed), .x_ev(x_ev), .x_data(x_data),
        .r_byte(p_rpt_byte), .r_data(p_rpt_data), .r_idx(p_rpt_idx), .r_kind(p_rpt_kind),
        .r_slot(p_rpt_slot), .r_end(p_rpt_end), .r_ok(p_rpt_ok),
        .desc_valid(p_desc_valid), .mouse_map(p_mouse_map), .stats(p_stats)
    );
`else
    assign a_cmd = 101'd0;      // no command source: nothing is changed
`endif

    // ---- pins -------------------------------------------------------------------
    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : g_data
            assign h_ulpi_data[i] = h_oe[i] ? h_o[i] : 1'bz;
            assign d_ulpi_data[i] = d_oe[i] ? d_o[i] : 1'bz;
`ifdef CTRL_USB
            assign c_ulpi_data[i] = c_oe[i] ? c_o[i] : 1'bz;
`endif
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
`ifdef CTRL_USB
            ODDRX1F u_cclk (.SCLK(clk60_phy), .RST(1'b0), .D0(1'b1), .D1(1'b0), .Q(c_ulpi_clk));
`endif
        end else begin : g_clk_ext
            assign h_ulpi_clk = 1'bz;
            assign d_ulpi_clk = 1'bz;
`ifdef CTRL_USB
            assign c_ulpi_clk = 1'bz;
`endif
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

    reg fault = 1'b0;
    always @(posedge clk60)
        fault <= !rst60 && (|st_drop_down || |st_drop_up);
`ifdef DEBUG_LEDS
    assign dbg_health = {|st_drop_down, |st_drop_up, |p_stats[23:16], |p_stats[23:20],
                         |p_stats[31:24], |p_stats[31:28]};
`endif

    assign led = {fault, |blink, st_high_speed, st_running, st_attached};
endmodule

`default_nettype wire
