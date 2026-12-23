// ctrl_link.v  -  control link: serial bytes from the second PC to adding-input commands.
//
//   CH343 module --UART--> uart_link --bytes--> km_cmd --+------------> a_cmd --> hid_add_input
//                <--UART-- uart_link <--bytes-- km_cmd   +-> curve_render -^      (in the core)
//                                                  ^------ a_stat (real buttons, "moving")
//
// uart_link is the serial port (docs/CH343-LINK.md), km_cmd decodes MAKCU text commands
// and Medius frames, curve_render spreads moves over time and plays stored curves.  This
// file joins them and packs the events into the core's a_cmd word (bit layout in
// hid_add_input.v).
//
// The same serial port also carries the app0 lane (app_stream.v, docs/APPS.md): frames
// that start "A5 5A".  From the PC, an A5 between commands followed by 5A is such a
// frame and goes to app_stream; an A5 followed by anything else is a Medius frame and
// goes to km_cmd, A5 included.  To the PC, a frame is sent whole, between two bytes of
// km_cmd's.
//
// Movement has two sources that can fall in the same clock: a count from the renderer
// and a move from the decoder.  The renderer goes first (it cannot wait); the decoder
// holds its move for that one clock.  A move with a spread time goes to the renderer
// and waits there until the move or curve before it has finished.  "Discard pending
// motion" also stops the renderer.
//
// STATUS: simulated (sim/test_ctrl_link.py).  Never run on hardware.

`default_nettype none

module ctrl_link #(
    parameter integer CLK_HZ       = 60000000,
    parameter integer BAUD_DEFAULT = 115200,
    parameter         FLOW         = 0,         // 1 = use RTS/CTS
    parameter         STREAM       = 1,         // 0 = leave the app0 lane (app_stream.v) out
    parameter         MEDIUS       = 1,         // 0 = MAKCU text only, no Medius frames
    parameter integer T_US         = 60,        // clocks per microsecond
    parameter integer US_PER_MS    = 1000
) (
    input  wire        clk,
    input  wire        rst,

`ifdef CTRL_USB
    // the byte stream of a USB serial port outside this module (rtl/usbdev/), in place
    // of the serial pins
    input  wire [7:0]  usb_rx_data,
    input  wire        usb_rx_valid,
    output wire        usb_rx_ready,
    output wire [7:0]  usb_tx_data,
    output wire        usb_tx_valid,
    input  wire        usb_tx_ready,
`else
    input  wire        uart_rx,
    output wire        uart_tx,
    input  wire        uart_cts_n,
    output wire        uart_rts_n,
`endif

    input  wire        dev_attached,
    input  wire [191:0] ep_table,       // from the core's report parser, for km.ep()
    output wire [100:0] a_cmd,
    input  wire [29:0] a_stat,

    // for the report stream (app_stream.v)
    input  wire        hs,
    input  wire [52:0] x_ev,
    input  wire [7:0]  x_data,
    input  wire        r_byte,
    input  wire [7:0]  r_data,
    input  wire [5:0]  r_idx,
    input  wire [1:0]  r_kind,
    input  wire [2:0]  r_slot,
    input  wire        r_end,
    input  wire        r_ok,
    input  wire        desc_valid,
    input  wire [53:0] mouse_map,
    input  wire [39:0] stats
);
    wire [7:0] u_rx_data, u_tx_data;
    wire       u_rx_valid, u_rx_ready, u_tx_valid, u_tx_ready;
    wire [31:0] u_baud;                 // the rate the serial port is running at
    wire        u_baud_chg;             // one-clock pulse: the rate just changed
    wire [7:0] rx_data, tx_data, s_tx_data;
    wire       rx_valid, rx_ready, tx_valid, tx_ready, s_tx_valid, s_tx_ready, s_mid;
    wire       km_idle, f_valid, f_done;

    // ---- bytes from the PC: km_cmd's, or a frame for app_stream
    reg  [1:0] dm;                      // 0 km_cmd, 1 an A5 is held, 2 handing it on, 3 frame
    wire       a5_here = STREAM && dm == 2'd0 && km_idle && u_rx_data == 8'hA5;
    assign rx_valid   = (dm == 2'd0 && u_rx_valid && !a5_here) || dm == 2'd2;
    assign rx_data    = (dm == 2'd2) ? 8'hA5 : u_rx_data;
    assign f_valid    = dm == 2'd3 && u_rx_valid && !f_done;
    assign u_rx_ready = (dm == 2'd0) ? (a5_here || rx_ready) :
                        (dm == 2'd1) ? (u_rx_data == 8'h5A) :
                        (dm == 2'd2) ? 1'b0 : !f_done;
    always @(posedge clk) begin
        if (rst) dm <= 2'd0;
        else case (dm)
        2'd0: if (u_rx_valid && a5_here) dm <= 2'd1;
        2'd1: if (u_rx_valid) dm <= (u_rx_data == 8'h5A) ? 2'd3 : 2'd2;
        2'd2: if (rx_ready) dm <= 2'd0;
        default: if (f_done) dm <= 2'd0;
        endcase
    end

    // ---- bytes to the PC: a frame is not interrupted, and does not start inside
    // anything of km_cmd's that is longer than a byte
    wire       s_sel = s_mid || !tx_valid;
    assign u_tx_valid = s_sel ? s_tx_valid : tx_valid;
    assign u_tx_data  = s_sel ? s_tx_data  : tx_data;
    assign tx_ready   = !s_sel && u_tx_ready;
    assign s_tx_ready = s_sel && u_tx_ready;

`ifdef CTRL_USB
    assign u_rx_data    = usb_rx_data;
    assign u_rx_valid   = usb_rx_valid;
    assign usb_rx_ready = u_rx_ready;
    assign usb_tx_data  = u_tx_data;
    assign usb_tx_valid = u_tx_valid;
    assign u_tx_ready   = usb_tx_ready;
    assign u_baud       = BAUD_DEFAULT;     // a USB serial port has no line rate: km.baud()
    assign u_baud_chg   = 1'b0;             // reads back the default
`else
    uart_link #(.CLK_HZ(CLK_HZ), .BAUD_DEFAULT(BAUD_DEFAULT)) u_uart (
        .clk(clk), .rst(rst),
        .uart_rx(uart_rx), .uart_tx(uart_tx), .uart_cts_n(uart_cts_n), .uart_rts_n(uart_rts_n),
        .cfg_flow(FLOW ? 1'b1 : 1'b0),
        .rx_data(u_rx_data), .rx_valid(u_rx_valid), .rx_ready(u_rx_ready),
        .tx_data(u_tx_data), .tx_valid(u_tx_valid), .tx_ready(u_tx_ready),
        .baud_set(1'b0), .baud_value(32'd0), .baud_reset(1'b0),
        .cur_baud(u_baud), .baud_changed(u_baud_chg), .baud_err(), .err_overrun(), .err_frame(),
        .cnt_overrun(), .cnt_frame(), .rx_level(), .tx_level()
    );
`endif

    wire        mv_valid, mv_now, key_valid, mv_ready;
    wire [15:0] mv_spread;
    wire        mv_us, mv_empty;
    wire        cv_we, play_go, play_stop, play_busy;
    wire [10:0] cv_addr, play_addr;
    wire [35:0] cv_data;
    wire [11:0] play_cnt;
    wire [3:0]  sel_m, sel_k, sel_val;
    wire        sel_set, cfg_add;
    wire [13:0] cfg_step;
    wire [1:0]  mv_kind, key_class;
    wire [15:0] mv_x, mv_y, key_usage;
    wire [4:0]  btn_force_on, btn_force_off, btn_lock;
    wire [5:0]  axis_lock;
    wire [2:0]  key_action;

    km_cmd #(.T_US(T_US), .US_PER_MS(US_PER_MS), .MEDIUS(MEDIUS), .BAUD_RESET(BAUD_DEFAULT)) u_km (
        .clk(clk), .rst(rst),
        .rx_data(rx_data), .rx_valid(rx_valid), .rx_ready(rx_ready),
        .tx_data(tx_data), .tx_valid(tx_valid), .tx_ready(tx_ready),
        .mv_valid(mv_valid), .mv_ready(mv_ready), .mv_kind(mv_kind), .mv_now(mv_now),
        .mv_x(mv_x), .mv_y(mv_y),
        .btn_force_on(btn_force_on), .btn_force_off(btn_force_off), .btn_lock(btn_lock),
        .axis_lock(axis_lock),
        .key_valid(key_valid), .key_ready(1'b1), .key_class(key_class),
        .key_usage(key_usage), .key_action(key_action),
        .phys_btn(a_stat[4:0]), .dev_attached(dev_attached), .add_moving(a_stat[5] || play_busy),
        .link_baud_set(u_baud_chg), .link_baud(u_baud),
        .mv_spread(mv_spread), .mv_us(mv_us), .mv_empty(mv_empty), .cv_we(cv_we), .cv_addr(cv_addr), .cv_data(cv_data),
        .play_go(play_go), .play_addr(play_addr), .play_cnt(play_cnt), .play_stop(play_stop),
        .play_busy(play_busy), .ep_table(ep_table), .sel_m(sel_m), .sel_k(sel_k),
        .sel_set(sel_set), .sel_val(sel_val), .rx_idle(km_idle)
    );

    generate if (STREAM) begin : g_stream
        app_stream #(.T_US(T_US), .HELLO_US(US_PER_MS * 1000)) u_stream (
            .clk(clk), .rst(rst),
            .f_valid(f_valid), .f_data(u_rx_data), .f_done(f_done),
            .tx_data(s_tx_data), .tx_valid(s_tx_valid), .tx_ready(s_tx_ready), .tx_mid(s_mid),
            .hs(hs), .x_start(x_ev[0]), .x_slot(x_ev[4:2]), .x_byte(x_ev[1]), .x_data(x_data),
            .x_commit(x_ev[5]), .x_mod(x_ev[6]), .x_synth(x_ev[7]),
            .x_dx(x_ev[23:8]), .x_dy(x_ev[39:24]), .x_wh(x_ev[47:40]), .x_btn(x_ev[52:48]),
            .r_byte(r_byte), .r_data(r_data), .r_idx(r_idx), .r_kind(r_kind), .r_slot(r_slot),
            .r_end(r_end), .r_ok(r_ok),
            .ep_table(ep_table), .desc_valid(desc_valid), .mouse_map(mouse_map), .stats(stats),
            .sel_m(sel_m),
            .cfg_add(cfg_add), .cfg_step(cfg_step), .sel_set(sel_set), .sel_val(sel_val)
        );
    end else begin : g_no_stream        // commands only: every byte is km_cmd's
        assign f_done     = 1'b0;
        assign s_tx_data  = 8'd0;
        assign s_tx_valid = 1'b0;
        assign s_mid      = 1'b0;
        assign cfg_add    = 1'b1;
        assign cfg_step   = 14'd16383;
        assign sel_set    = 1'b0;
        assign sel_val    = 4'd0;
    end endgenerate

    // ---- renderer
    wire        to_rend = mv_valid && mv_kind == 2'd0 && mv_spread != 16'd0;
    wire        imm_ready, r_valid;
    wire [15:0] r_x, r_y;
    wire [25:0] spread_us = mv_us ? {10'd0, mv_spread} : mv_spread * US_PER_MS;

    curve_render #(.AW(11), .T_US(T_US)) u_curve (
        .clk(clk), .rst(rst),
        .wr_en(cv_we), .wr_addr(cv_addr), .wr_data(cv_data),
        .play_go(play_go), .play_addr(play_addr), .play_cnt(play_cnt),
        .stop(play_stop || (mv_valid && mv_kind == 2'd3 && mv_ready)),
        .imm_valid(to_rend), .imm_ready(imm_ready), .imm_dt(spread_us[19:0]),
        .imm_dx(mv_x), .imm_dy(mv_y), .imm_empty(mv_empty),
        .mv_valid(r_valid), .mv_x(r_x), .mv_y(r_y),
        .busy(play_busy), .pos()
    );

    assign mv_ready = to_rend ? imm_ready : !r_valid;

    wire        o_valid = r_valid || (mv_valid && !to_rend);
    wire [1:0]  o_kind  = r_valid ? 2'd0  : mv_kind;
    // A move that comes whole from a command, as against a count the renderer hands out:
    // hid_add_state gives each of those a report of its own.
    wire        o_now   = r_valid ? 1'b0  : (mv_kind == 2'd0);
    wire [15:0] o_x     = r_valid ? r_x   : mv_x;
    wire [15:0] o_y     = r_valid ? r_y   : mv_y;

    // With adding input switched off (a setting on the app0 lane) every command is
    // still decoded and answered, and none of it reaches the relay.
    wire [78:0] cmd = {key_action, key_usage, key_class, key_valid,
                       axis_lock, btn_lock, btn_force_off, btn_force_on,
                       o_y, o_x, o_now, o_kind, o_valid};
    assign a_cmd = {14'd16383 - cfg_step, sel_k, sel_m, cfg_add ? cmd : 79'd0};
endmodule

`default_nettype wire
