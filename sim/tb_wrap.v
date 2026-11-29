// tb_wrap.v  -  simulation only.
// Packs the core's pins into two vectors so the Python testbench reads and writes
// one word per clock instead of forty separate signals.

`default_nettype none

module tb_wrap #(
    parameter integer FAST_MULT   = 4,
    parameter         HS_ENABLE   = 1'b1,
    parameter integer HS_CUSHION  = 2,
    parameter [23:0]  T_PHY_RESET = 24'd6000,
    parameter [23:0]  T_PHY_BOOT  = 24'd600000,
    parameter [23:0]  T_SETTLE    = 24'd6000,
    parameter [23:0]  T_ATTACH    = 24'd6000000,
    parameter [23:0]  T_DETACH    = 24'd240,
    parameter [23:0]  T_PROBE     = 24'd720000,
    parameter [23:0]  T_UCH       = 24'd63000,
    parameter [23:0]  T_WTHS      = 24'd150000,
    parameter [23:0]  T_DEVCH     = 24'd480000,
    parameter [23:0]  T_CHIRP     = 24'd2520,
    parameter [23:0]  T_HSIDLE    = 24'd180000,
    parameter [23:0]  T_WTRSTHS   = 24'd12000
) (
    input  wire        clk60,
    input  wire        clk_fast,
    input  wire        rst,
    input  wire [19:0] pins_in,     // {d_nxt, d_dir, d_data_i[7:0], h_nxt, h_dir, h_data_i[7:0]}
    output wire [63:0] pins_out
);
    wire [7:0] h_data_o, h_data_oe, d_data_o, d_data_oe;
    wire       h_stp, d_stp, phy_rst;
    wire       st_attached, st_running, st_low_speed, st_high_speed, st_dev_hs;
    wire [1:0] st_dir;
    wire [5:0] st_ctrl;
    wire [7:0] st_drop_down, st_drop_up;

    usb_relay_core #(
        .FAST_MULT(FAST_MULT), .HS_ENABLE(HS_ENABLE), .HS_CUSHION(HS_CUSHION),
        .T_PHY_RESET(T_PHY_RESET), .T_PHY_BOOT(T_PHY_BOOT), .T_SETTLE(T_SETTLE),
        .T_ATTACH(T_ATTACH), .T_DETACH(T_DETACH), .T_PROBE(T_PROBE), .T_UCH(T_UCH),
        .T_WTHS(T_WTHS), .T_DEVCH(T_DEVCH), .T_CHIRP(T_CHIRP), .T_HSIDLE(T_HSIDLE),
        .T_WTRSTHS(T_WTRSTHS)
    ) dut (
        .clk60(clk60), .rst60(rst), .clk_fast(clk_fast), .rst_fast(rst),
        .h_data_i(pins_in[7:0]),   .h_data_o(h_data_o), .h_data_oe(h_data_oe),
        .h_dir(pins_in[8]),        .h_nxt(pins_in[9]),  .h_stp(h_stp),
        .d_data_i(pins_in[17:10]), .d_data_o(d_data_o), .d_data_oe(d_data_oe),
        .d_dir(pins_in[18]),       .d_nxt(pins_in[19]), .d_stp(d_stp),
        .phy_rst(phy_rst),
        .st_attached(st_attached), .st_running(st_running), .st_low_speed(st_low_speed),
        .st_high_speed(st_high_speed), .st_dev_hs(st_dev_hs),
        .st_dir(st_dir), .st_ctrl(st_ctrl),
        .st_drop_down(st_drop_down), .st_drop_up(st_drop_up)
    );

    // [16:0]  host-side PHY   {stp, oe[7:0], o[7:0]}
    // [33:17] device-side PHY {stp, oe[7:0], o[7:0]}
    // [34] phy_rst  [35] attached  [36] running  [37] low speed  [39:38] FS/LS direction
    // [45:40] controller state  [46] high speed  [47] device HS capable
    // [55:48] HS packets dropped host->device  [63:56] device->host
    assign pins_out = {st_drop_up, st_drop_down, st_dev_hs, st_high_speed, st_ctrl, st_dir,
                       st_low_speed, st_running, st_attached, phy_rst,
                       d_stp, d_data_oe, d_data_o,
                       h_stp, h_data_oe, h_data_o};
endmodule

`default_nettype wire
