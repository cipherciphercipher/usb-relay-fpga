// Test wrapper: ctrl_link at 4 Mbaud with short milliseconds.
`default_nettype none
module tb_ctrl (
    input  wire        clk,
    input  wire        rst,
    input  wire        uart_rx,
    output wire        uart_tx,
    input  wire        dev_attached,
    input  wire [191:0] ep_table,
    output wire [100:0] a_cmd,
    input  wire [29:0] a_stat,
    // report stream: tb_wrap's tap_out, and what else app_stream reads
    input  wire        hs,
    input  wire [83:0] tap,
    input  wire [53:0] mouse_map,
    input  wire [39:0] stats
);
    ctrl_link #(.BAUD_DEFAULT(4000000), .T_US(2), .US_PER_MS(10)) u (
        .clk(clk), .rst(rst), .uart_rx(uart_rx), .uart_tx(uart_tx),
        .uart_cts_n(1'b0), .uart_rts_n(),
        .dev_attached(dev_attached), .ep_table(ep_table), .a_cmd(a_cmd), .a_stat(a_stat),
        .hs(hs), .x_ev(tap[52:0]), .x_data(tap[60:53]),
        .r_byte(tap[61]), .r_data(tap[69:62]), .r_idx(tap[75:70]), .r_kind(tap[77:76]),
        .r_slot(tap[80:78]), .r_end(tap[81]), .r_ok(tap[82]), .desc_valid(tap[83]),
        .mouse_map(mouse_map), .stats(stats)
    );
endmodule

// The same without the Medius binary format: MAKCU text and the app0 lane only.
module tb_ctrl_text (
    input  wire        clk,
    input  wire        rst,
    input  wire        uart_rx,
    output wire        uart_tx,
    input  wire        dev_attached,
    input  wire [191:0] ep_table,
    output wire [100:0] a_cmd,
    input  wire [29:0] a_stat,
    // report stream: tb_wrap's tap_out, and what else app_stream reads
    input  wire        hs,
    input  wire [83:0] tap,
    input  wire [53:0] mouse_map,
    input  wire [39:0] stats
);
    ctrl_link #(.BAUD_DEFAULT(4000000), .T_US(2), .US_PER_MS(10), .MEDIUS(0)) u (
        .clk(clk), .rst(rst), .uart_rx(uart_rx), .uart_tx(uart_tx),
        .uart_cts_n(1'b0), .uart_rts_n(),
        .dev_attached(dev_attached), .ep_table(ep_table), .a_cmd(a_cmd), .a_stat(a_stat),
        .hs(hs), .x_ev(tap[52:0]), .x_data(tap[60:53]),
        .r_byte(tap[61]), .r_data(tap[69:62]), .r_idx(tap[75:70]), .r_kind(tap[77:76]),
        .r_slot(tap[80:78]), .r_end(tap[81]), .r_ok(tap[82]), .desc_valid(tap[83]),
        .mouse_map(mouse_map), .stats(stats)
    );
endmodule
`default_nettype wire
