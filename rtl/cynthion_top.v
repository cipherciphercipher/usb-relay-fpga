// cynthion_top.v  -  usb_relay_top on a Cynthion r1.4 board.
//
// Port use:
//   AUX (USB-C)       -> the PC (host side of the relay), aux_phy
//   TARGET-A (USB-A)  -> the mouse (device side of the relay), target_phy
//   CONTROL (USB-C)   -> left to the board's debug controller, so the FPGA can always be
//                        reloaded from a PC.  This design never claims the CONTROL port.
//   TARGET-C          -> not used.  It shares the TARGET PHY with TARGET-A.
//
// Power: the mouse gets the PC's 5 V.  AUX VBUS is switched through to TARGET-A
// (aux_vbus_en); the other two pass-through switches stay off and the TARGET-A
// discharge stays off.  With no cable in AUX the mouse has no power.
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
    parameter integer HS_CUSHION   = 2,
    parameter integer ULPI_CLK_PHASE = 6
) (
    input  wire        clk_60mhz,

    // AUX PHY: faces the PC
    inout  wire [7:0]  aux_data,
    input  wire        aux_dir,
    input  wire        aux_nxt,
    output wire        aux_stp,
    output wire        aux_clk,
    output wire        aux_rst_n,

    // TARGET PHY: faces the mouse
    inout  wire [7:0]  tgt_data,
    input  wire        tgt_dir,
    input  wire        tgt_nxt,
    output wire        tgt_stp,
    output wire        tgt_clk,
    output wire        tgt_rst_n,

    // VBUS switches
    output wire        aux_vbus_en,
    output wire        control_vbus_en,
    output wire        target_c_vbus_en,
    output wire        target_a_discharge,

    // FPGA LEDs 0..5 (low = lit)
    output wire [5:0]  led_n,

    // pins tied to the supplies on the board, driven to the same level
    output wire [30:0] pseudo_vccio,
    output wire [19:0] pseudo_gnd
);
    wire [3:0] st;      // {activity, high speed, relay running, device attached}

    usb_relay_top #(
        .HS_ENABLE(HS_ENABLE),
        .HS_CUSHION(HS_CUSHION),
        .FORWARD_ULPI_CLK(1),
        .ULPI_CLK_PHASE(ULPI_CLK_PHASE),
        .PHY_RESET_ACTIVE_LOW(1)
    ) u_relay (
        .clk_in(clk_60mhz),
        .h_ulpi_data(aux_data), .h_ulpi_dir(aux_dir), .h_ulpi_nxt(aux_nxt),
        .h_ulpi_stp(aux_stp),   .h_ulpi_clk(aux_clk), .h_ulpi_rst(aux_rst_n),
        .d_ulpi_data(tgt_data), .d_ulpi_dir(tgt_dir), .d_ulpi_nxt(tgt_nxt),
        .d_ulpi_stp(tgt_stp),   .d_ulpi_clk(tgt_clk), .d_ulpi_rst(tgt_rst_n),
        .led(st)
    );

    assign aux_vbus_en        = 1'b1;
    assign control_vbus_en    = 1'b0;
    assign target_c_vbus_en   = 1'b0;
    assign target_a_discharge = 1'b0;

    // LED0 attached, LED1 running, LED2 high speed, LED3 activity, LED4 "design loaded", LED5 off
    assign led_n = ~{1'b0, 1'b1, st[3], st[2], st[1], st[0]};

    assign pseudo_vccio = {31{1'b1}};
    assign pseudo_gnd   = {20{1'b0}};
endmodule

`default_nettype wire
