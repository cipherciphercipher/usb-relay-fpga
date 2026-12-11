// tb_wrap.v  -  simulation only.
// Packs the core's pins into two vectors so the Python testbench reads and writes
// one word per clock instead of forty separate signals.

`default_nettype none

module tb_wrap #(
    parameter integer FAST_MULT   = 4,
    parameter         HS_ENABLE   = 1'b1,
    parameter integer HS_WAIT     = 0,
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
    output wire [63:0] pins_out,
    output wire [642:0] parser_out, // report parser, see below
    input  wire [100:0] add_in,     // adding input: commands, see hid_add_input.v
    output wire [29:0]  add_out,    //   and its status
    // for the report stream: [52:0] x_ev  [60:53] x_data  [61] rpt_byte  [69:62] rpt_data
    // [75:70] rpt_idx  [77:76] rpt_kind  [80:78] rpt_slot  [81] rpt_end  [82] rpt_ok
    // [83] desc_valid
    output wire [83:0]  tap_out
);
    wire [52:0] x_ev;
    wire [7:0]  x_data, p_rpt_data;
    wire        p_rpt_byte, p_rpt_end, p_rpt_ok, p_desc_valid;
    wire [5:0]  p_rpt_idx;
    wire [1:0]  p_rpt_kind;
    wire [2:0]  p_rpt_slot;
    assign tap_out = {p_desc_valid, p_rpt_ok, p_rpt_end, p_rpt_slot, p_rpt_kind, p_rpt_idx,
                      p_rpt_data, p_rpt_byte, x_data, x_ev};
    wire [7:0] h_data_o, h_data_oe, d_data_o, d_data_oe;
    wire       h_stp, d_stp, phy_rst;
    wire       st_attached, st_running, st_low_speed, st_high_speed, st_dev_hs;
    wire [1:0] st_dir;
    wire [5:0] st_ctrl;
    wire [7:0] st_drop_down, st_drop_up;

    usb_relay_core #(
        .FAST_MULT(FAST_MULT), .HS_ENABLE(HS_ENABLE), .HS_WAIT(HS_WAIT),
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
        .st_drop_down(st_drop_down), .st_drop_up(st_drop_up),
        .p_rpt_byte(p_rpt_byte), .p_rpt_data(p_rpt_data), .p_rpt_idx(p_rpt_idx),
        .p_rpt_kind(p_rpt_kind), .p_rpt_slot(p_rpt_slot),
        .p_rpt_end(p_rpt_end), .p_rpt_ok(p_rpt_ok), .p_rpt_len(),
        .p_mouse_rpt(p_mouse_rpt), .p_mouse_len(p_mouse_len), .p_mouse_cnt(p_mouse_cnt),
        .p_kbd_rpt(p_kbd_rpt), .p_kbd_len(p_kbd_len), .p_kbd_cnt(p_kbd_cnt),
        .p_ep_table(p_ep_table), .p_stats(p_stats),
        .p_desc_valid(p_desc_valid), .p_mouse_map(p_mouse_map),
        .p_desc_k_valid(), .p_kbd_map(p_kbd_map), .p_pan_map(p_pan_map),
        .a_cmd(add_in), .a_stat(add_out), .x_ev(x_ev), .x_data(x_data)
    );
    wire [53:0]  p_mouse_map;
    wire [47:0]  p_kbd_map;
    wire [6:0]   p_pan_map;

    wire [127:0] p_mouse_rpt, p_kbd_rpt;
    wire [6:0]   p_mouse_len, p_kbd_len;
    wire [15:0]  p_mouse_cnt, p_kbd_cnt;
    wire [191:0] p_ep_table;
    wire [39:0]  p_stats;

    // [15:0] mouse reports  [31:16] keyboard reports  [38:32] mouse length
    // [45:39] keyboard length  [173:46] mouse report  [301:174] keyboard report
    // [493:302] endpoint table  [533:494] statistics  [587:534] mouse report layout
    // [635:588] keyboard report layout  [642:636] horizontal scroll {byte[5:0], present}
    assign parser_out = {p_pan_map, p_kbd_map, p_mouse_map, p_stats, p_ep_table, p_kbd_rpt, p_mouse_rpt, p_kbd_len, p_mouse_len,
                         p_kbd_cnt, p_mouse_cnt};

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
