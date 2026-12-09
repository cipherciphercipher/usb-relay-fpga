// cynthion_uart_check.v  -  build check only: the relay (cynthion_top, unchanged) plus the
// CH343 serial link on PMOD A, with every byte received looped straight back.
//
// It shows that uart_link places, routes and meets timing next to the relay on the real
// Cynthion pins, and gives a bit-stream that host/ch343_link.py's `echo` command can test.
// Until the command parser is connected, it is not part of the relay build itself.
//
// PMOD A (3.3 V, Pmod numbering; pin 5 = GND, pin 6 = 3.3 V):
//   pin 1  C9   uart_tx     FPGA -> CH343 RXD
//   pin 2  B9   uart_rx     CH343 TXD -> FPGA
//   pin 3  D11  uart_rts_n  FPGA -> CH343 CTS#   (only with FLOW = 1)
//   pin 4  C12  uart_cts_n  CH343 RTS# -> FPGA   (only with FLOW = 1)
// Set the CH343 module's I/O supply (VIO) to 3.3 V.

`default_nettype none

module cynthion_uart_check #(
    parameter FLOW = 0
) (
    input  wire        clk_60mhz,
    inout  wire [7:0]  ctl_data,
    input  wire        ctl_dir,
    input  wire        ctl_nxt,
    output wire        ctl_stp,
    output wire        ctl_clk,
    output wire        ctl_rst_n,
    inout  wire [7:0]  tgt_data,
    input  wire        tgt_dir,
    input  wire        tgt_nxt,
    output wire        tgt_stp,
    output wire        tgt_clk,
    output wire        tgt_rst_n,
    output wire        aux_rst_n,
    output wire        fpga_adv,
    output wire        aux_vbus_en,
    output wire        control_vbus_en,
    output wire        target_c_vbus_en,
    output wire        target_a_discharge,
    output wire [5:0]  led_n,
    output wire [30:0] pseudo_vccio,
    output wire [19:0] pseudo_gnd,

    input  wire        uart_rx,
    output wire        uart_tx,
    input  wire        uart_cts_n,
    output wire        uart_rts_n
);
    cynthion_top u_relay (
        .clk_60mhz(clk_60mhz),
        .ctl_data(ctl_data), .ctl_dir(ctl_dir), .ctl_nxt(ctl_nxt), .ctl_stp(ctl_stp),
        .ctl_clk(ctl_clk), .ctl_rst_n(ctl_rst_n),
        .tgt_data(tgt_data), .tgt_dir(tgt_dir), .tgt_nxt(tgt_nxt), .tgt_stp(tgt_stp),
        .tgt_clk(tgt_clk), .tgt_rst_n(tgt_rst_n),
        .aux_rst_n(aux_rst_n), .fpga_adv(fpga_adv),
        .aux_vbus_en(aux_vbus_en), .control_vbus_en(control_vbus_en),
        .target_c_vbus_en(target_c_vbus_en), .target_a_discharge(target_a_discharge),
        .led_n(led_n), .pseudo_vccio(pseudo_vccio), .pseudo_gnd(pseudo_gnd));

    // power-on reset for the link
    reg [3:0] por = 4'd0;
    wire      rst = !por[3];
    always @(posedge clk_60mhz)
        if (rst) por <= por + 1'b1;

    wire [7:0] b;
    wire       b_valid, b_ready;

    uart_link #(.CLK_HZ(60000000)) u_link (
        .clk(clk_60mhz), .rst(rst),
        .uart_rx(uart_rx), .uart_tx(uart_tx),
        .uart_cts_n(uart_cts_n), .uart_rts_n(uart_rts_n), .cfg_flow(FLOW[0]),
        .rx_data(b), .rx_valid(b_valid), .rx_ready(b_ready),
        .tx_data(b), .tx_valid(b_valid), .tx_ready(b_ready),
        .baud_set(1'b0), .baud_value(32'd0), .baud_reset(1'b0),
        .cur_baud(), .baud_changed(), .baud_err(), .err_overrun(), .err_frame(),
        .cnt_overrun(), .cnt_frame(), .rx_level(), .tx_level());
endmodule

`default_nettype wire
