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
    parameter integer ULPI_CLK_PHASE = 6,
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

    // AUX PHY: reserved, held in reset
    output wire        aux_rst_n,

    // tells Apollo the FPGA wants the CONTROL port
    output reg         fpga_adv,

    // VBUS switches
    output wire        aux_vbus_en,
    output wire        control_vbus_en,
    output wire        target_c_vbus_en,
    output wire        target_a_discharge,

`ifdef CTRL_UART
    // PMOD A pins 1..4: CH343 serial module, the control link (docs/CH343-LINK.md)
    input  wire        uart_rx,
    output wire        uart_tx,
    input  wire        uart_cts_n,
    output wire        uart_rts_n,
`endif

    // FPGA LEDs 0..5 (low = lit)
    output wire [5:0]  led_n,

    // pins tied to the supplies on the board, driven to the same level
    output wire [30:0] pseudo_vccio,
    output wire [19:0] pseudo_gnd
);
    wire [4:0] st;      // {fault, activity, high speed, relay running, device attached}

    usb_relay_top #(
        .HS_ENABLE(HS_ENABLE),
        .HS_WAIT(HS_WAIT),
        .FORWARD_ULPI_CLK(1),
        .ULPI_CLK_PHASE(ULPI_CLK_PHASE),
        .PHY_RESET_ACTIVE_LOW(1)
    ) u_relay (
        .clk_in(clk_60mhz),
        .h_ulpi_data(ctl_data), .h_ulpi_dir(ctl_dir), .h_ulpi_nxt(ctl_nxt),
        .h_ulpi_stp(ctl_stp),   .h_ulpi_clk(ctl_clk), .h_ulpi_rst(ctl_rst_n),
        .d_ulpi_data(tgt_data), .d_ulpi_dir(tgt_dir), .d_ulpi_nxt(tgt_nxt),
        .d_ulpi_stp(tgt_stp),   .d_ulpi_clk(tgt_clk), .d_ulpi_rst(tgt_rst_n),
`ifdef CTRL_UART
        .uart_rx(uart_rx), .uart_tx(uart_tx), .uart_cts_n(uart_cts_n), .uart_rts_n(uart_rts_n),
`endif
        .led(st)
    );

    // FPGA_ADV: toggle every 10 ms from the board oscillator (20 ms period).
    reg [19:0] adv_timer = 20'd0;
    initial fpga_adv = 1'b0;
    always @(posedge clk_60mhz) begin
        if (adv_timer == ADV_HALF_PERIOD - 1) begin
            adv_timer <= 20'd0;
            fpga_adv  <= ~fpga_adv;
        end else begin
            adv_timer <= adv_timer + 20'd1;
        end
    end

    assign aux_rst_n          = 1'b0;
    assign aux_vbus_en        = 1'b0;
    assign control_vbus_en    = 1'b1;
    assign target_c_vbus_en   = 1'b0;
    assign target_a_discharge = 1'b0;

    // LED0 attached, LED1 running, LED2 high speed, LED3 activity, LED4 "design loaded",
    // LED5 fault: a high-speed packet was dropped or ended as an error since power-up
    assign led_n = ~{st[4], 1'b1, st[3], st[2], st[1], st[0]};

    assign pseudo_vccio = {31{1'b1}};
    assign pseudo_gnd   = {20{1'b0}};
endmodule

`default_nettype wire
