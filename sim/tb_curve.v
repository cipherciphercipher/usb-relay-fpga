// Test wrapper: curve_render with 4 clocks per microsecond.
`default_nettype none
module tb_curve (
    input  wire        clk,
    input  wire        rst,
    input  wire        wr_en,
    input  wire [10:0] wr_addr,
    input  wire [35:0] wr_data,
    input  wire        play_go,
    input  wire [10:0] play_addr,
    input  wire [11:0] play_cnt,
    input  wire        stop,
    input  wire        imm_valid,
    output wire        imm_ready,
    input  wire [19:0] imm_dt,
    input  wire [15:0] imm_dx,
    input  wire [15:0] imm_dy,
    input  wire        imm_empty,
    output wire        mv_valid,
    output wire [15:0] mv_x,
    output wire [15:0] mv_y,
    output wire        busy,
    output wire [10:0] pos
);
    curve_render #(.AW(11), .T_US(4)) u (
        .clk(clk), .rst(rst), .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .play_go(play_go), .play_addr(play_addr), .play_cnt(play_cnt), .stop(stop),
        .imm_valid(imm_valid), .imm_ready(imm_ready), .imm_dt(imm_dt), .imm_dx(imm_dx),
        .imm_dy(imm_dy), .imm_empty(imm_empty), .mv_valid(mv_valid), .mv_x(mv_x), .mv_y(mv_y), .busy(busy), .pos(pos)
    );
endmodule
`default_nettype wire
