// cynthion_top.v  -  usb_relay_top on a Cynthion r1.4 board.
//
// Port use:
//   CONTROL (USB-C)   -> the PC (host side of the relay), control_phy
//   TARGET-A (USB-A)  -> the mouse (device side of the relay), target_phy
//   AUX (USB-C)       -> kept for the control interface to the second PC (app0/app1,
//                        not built yet).  Its PHY is held in reset, so the port is quiet.
//   TARGET-C          -> not used.  It shares the TARGET PHY with TARGET-A.
//
// CONTROL is shared with the board's debug controller (Apollo), which uses it to load
// the FPGA.  Apollo hands the port to the FPGA only while the FPGA toggles the FPGA_ADV
// pin (here: fpga_adv, a 20 ms square wave, as GSG's ApolloAdvertiser does), and only
// after `apollo configure`, which allows the takeover.  Pressing PROGRAM gives the port
// back to Apollo so the board can be reloaded.
//
// Power: the mouse gets the PC's 5 V.  CONTROL VBUS is switched through to TARGET-A
// (control_vbus_en); the other two pass-through switches stay off and the TARGET-A
// discharge stays off.  With no cable in CONTROL the mouse has no power.
//
// Pins come from Great Scott Gadgets' r1.4 board description (cynthion_r1_4.py) and are
// in syn/cynthion_r1_4.lpf.  The pseudo-supply pins are driven the same way GSG's own
// gateware drives them.
//
// The board's 60 MHz oscillator (A8) feeds the PLL; the FPGA forwards 60 MHz to both PHYs
// (the USB3343s run in ULPI clock-input mode), so both links share one clock.

`default_nettype none

module cynthion_top #(
    parameter HS_ENABLE            = 1,
    parameter integer HS_WAIT      = 0,
    parameter integer ULPI_CLK_PHASE = 0,          // measured on the board: 7, 0 and 1 work with
                                                   // the full build, 6 and 2 do not (docs/TECHNICAL.md)
    parameter integer ADV_HALF_PERIOD = 600000     // 10 ms at 60 MHz
) (
    input  wire        clk_60mhz,

    // CONTROL PHY: faces the PC
    inout  wire [7:0]  ctl_data,
    input  wire        ctl_dir,
    input  wire        ctl_nxt,
    output wire        ctl_stp,
    output wire        ctl_clk,
    output wire        ctl_rst_n,

    // TARGET PHY: faces the mouse
    inout  wire [7:0]  tgt_data,
    input  wire        tgt_dir,
    input  wire        tgt_nxt,
    output wire        tgt_stp,
    output wire        tgt_clk,
    output wire        tgt_rst_n,

`ifdef CTRL_USB
    // AUX PHY: the command port for the second PC (a USB serial port, rtl/usbdev/)
    inout  wire [7:0]  aux_data,
    input  wire        aux_dir,
    input  wire        aux_nxt,
    output wire        aux_stp,
    output wire        aux_clk,
`endif
    // AUX PHY reset: held in reset unless it is the command port
    output wire        aux_rst_n,

    // tells Apollo the FPGA wants the CONTROL port
    output reg         fpga_adv,

    // VBUS switches
    output wire        aux_vbus_en,
    output wire        control_vbus_en,
    output wire        target_c_vbus_en,
    output wire        target_a_discharge,

`ifdef CTRL_UART
`ifndef CTRL_USB
    // PMOD A pins 1..4: CH343 serial module, the control link (docs/CH343-LINK.md)
    input  wire        uart_rx,
    output wire        uart_tx,
    input  wire        uart_cts_n,
    output wire        uart_rts_n,
`endif
`endif

`ifdef DEBUG_LEDS
    // bring-up build (syn/build.py --debug-leds): USER button and the board's direct
    // inputs from the TARGET D+ / D- lines
    input  wire        user_btn_n,
    input  wire        tgt_dp_raw,
    input  wire        tgt_dm_raw,
`endif

    // FPGA LEDs 0..5 (low = lit)
    output wire [5:0]  led_n,

    // pins tied to the supplies on the board, driven to the same level
    output wire [30:0] pseudo_vccio,
    output wire [19:0] pseudo_gnd
);
    wire [4:0] st;      // {fault, activity, high speed, relay running, device attached}
`ifdef DEBUG_LEDS
    wire [9:0] dbg;     // {device D+, D-, host D+, D- (PHY serial mode), port controller state}
    wire [5:0] dbg_health;
`endif

    usb_relay_top #(
        .HS_ENABLE(HS_ENABLE),
        .HS_WAIT(HS_WAIT),
        .FORWARD_ULPI_CLK(1),
        .ULPI_CLK_PHASE(ULPI_CLK_PHASE),
        .PHY_RESET_ACTIVE_LOW(1),
        .SWAP_DPDM(1)       // r1.4 routes each PHY's DP pin to connector D- and DM to D+
    ) u_relay (
        .clk_in(clk_60mhz),
        .h_ulpi_data(ctl_data), .h_ulpi_dir(ctl_dir), .h_ulpi_nxt(ctl_nxt),
        .h_ulpi_stp(ctl_stp),   .h_ulpi_clk(ctl_clk), .h_ulpi_rst(ctl_rst_n),
        .d_ulpi_data(tgt_data), .d_ulpi_dir(tgt_dir), .d_ulpi_nxt(tgt_nxt),
        .d_ulpi_stp(tgt_stp),   .d_ulpi_clk(tgt_clk), .d_ulpi_rst(tgt_rst_n),
`ifdef CTRL_UART
`ifdef CTRL_USB
        .c_ulpi_data(aux_data), .c_ulpi_dir(aux_dir), .c_ulpi_nxt(aux_nxt),
        .c_ulpi_stp(aux_stp),   .c_ulpi_clk(aux_clk), .c_ulpi_rst(aux_rst_n),
`else
        .uart_rx(uart_rx), .uart_tx(uart_tx), .uart_cts_n(uart_cts_n), .uart_rts_n(uart_rts_n),
`endif
`endif
`ifdef DEBUG_LEDS
        .dbg(dbg), .dbg_health(dbg_health),
`endif
        .led(st)
    );

    // FPGA_ADV: toggle every 10 ms from the board oscillator (20 ms period).
    reg [19:0] adv_timer = 20'd0;
    initial fpga_adv = 1'b0;
    always @(posedge clk_60mhz) begin
        if (adv_timer == ADV_HALF_PERIOD - 1) begin
            adv_timer <= 20'd0;
`ifndef DEBUG_NO_ADV
            fpga_adv  <= ~fpga_adv;     // --no-takeover leaves CONTROL with Apollo
`endif
        end else begin
            adv_timer <= adv_timer + 20'd1;
        end
    end

`ifndef CTRL_USB
    assign aux_rst_n          = 1'b0;
`endif
    assign aux_vbus_en        = 1'b0;
    assign control_vbus_en    = 1'b1;
    assign target_c_vbus_en   = 1'b0;
    assign target_a_discharge = 1'b0;

    // LED0 attached, LED1 running, LED2 high speed, LED3 activity, LED4 "design loaded",
    // LED5 fault: a high-speed packet was dropped or ended as an error since power-up
`ifdef DEBUG_LEDS
    // Bring-up view.  USER released: LED5..0 = port controller state (relay_ctrl ST_*).
    // USER held, with --no-takeover: LED5 TARGET D+ at the FPGA pin, LED4 D- at the pin,
    // LED3 D+ as the TARGET PHY reports it, LED2 D- from the PHY, LED1 TARGET PHY DIR,
    // LED0 blinks.
    // USER held, otherwise: packet health since the design was loaded (all dark = clean):
    // LED5 a high-speed packet was lost host->device, LED4 lost device->host, LED3 at
    // least one bad packet (PID or CRC) seen, LED2 at least 16, LED1 at least one data
    // packet repeated by the device, LED0 at least 16.
    reg [1:0]  btn_s, rdp_s, rdm_s;
    reg [24:0] hb = 25'd0;
    always @(posedge clk_60mhz) begin
        btn_s <= {btn_s[0], ~user_btn_n};
        rdp_s <= {rdp_s[0], tgt_dp_raw};
        rdm_s <= {rdm_s[0], tgt_dm_raw};
        hb    <= hb + 25'd1;
    end
`ifdef DEBUG_NO_ADV
    wire [5:0] page_b = {rdp_s[1], rdm_s[1], dbg[9], dbg[8], tgt_dir, hb[24]};
`else
    wire [5:0] page_b = dbg_health;
`endif
    assign led_n = ~(btn_s[1] ? page_b : dbg[5:0]);
`else
    assign led_n = ~{st[4], 1'b1, st[3], st[2], st[1], st[0]};
`endif

    assign pseudo_vccio = {31{1'b1}};
    assign pseudo_gnd   = {20{1'b0}};
endmodule

`default_nettype wire
