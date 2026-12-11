// uart_link.v  -  byte-stream link to a CH343 USB-to-serial chip.
//
// The second PC talks to the FPGA through a CH343 module.  To the PC the CH343 is an
// ordinary COM port (the chip supports the operating system's built-in CDC driver, so
// nothing is installed); to the FPGA it is a plain 3.3 V UART:
//
//     second PC <--USB--> CH343 <--UART--> FPGA (this module) <--bytes--> command parser
//
// Line format: 8 data bits, no parity, 1 stop bit, LSB first.  Any baud rate from about
// CLK_HZ / 65536 up to CLK_HZ / MIN_CLKS_PER_BIT (60 MHz: 916 bit/s .. 7.5 Mbit/s); the
// CH343 itself does 50 bit/s .. 6 Mbit/s.  The rate is set by a fractional divider in
// 1/256 clock steps, so 115200 at 60 MHz (520.83 clocks per bit) has no drift.
//
// Interfaces (all in the clk domain, synchronous active-high rst):
//   rx_*  bytes from the PC, valid/ready.  A byte moves on an edge where both are high.
//   tx_*  bytes to the PC, valid/ready.
//   Each direction has its own FIFO (2**RX_AW, 2**TX_AW bytes).
//
// Flow control (cfg_flow = 1): rts_n goes high (stop) while fewer than RTS_MARGIN bytes are
// free in the receive FIFO, and the transmitter starts a byte only while cts_n is low.
// Wire FPGA rts_n -> CH343 CTS# and CH343 RTS# -> FPGA cts_n, and enable hardware flow
// control on the PC side.  With cfg_flow = 0, rts_n stays low and cts_n is ignored.
// A byte that arrives with the receive FIFO full is dropped and counted (cnt_overrun).
//
// Baud rate:
//   - BAUD_DEFAULT after reset and on baud_reset.
//   - baud_set with baud_value (bit/s) from the design (e.g. the command parser).
//   - MAKCU_SWITCH = 1: the MAKCU baud-change frame  DE AD 05 00 A5 b0 b1 b2 b3
//     (b0..b3 = new rate, little-endian; 00 09 3D 00 = 4,000,000) is recognised as it is
//     received and removed from the byte stream.  The new rate applies to every byte that
//     starts after the frame's last byte.  Bytes that only begin like the frame are passed
//     on unchanged, in order, as soon as they stop matching, or after HOLD_TIMEOUT clocks
//     with no further byte.
//   A rate is accepted only if it gives MIN_CLKS_PER_BIT .. 65535 clocks per bit; anything
//   else is refused (baud_err) and the rate stays as it was.  A new rate never cuts a byte
//   short: the receiver and transmitter each take the rate at the start of a byte.

`default_nettype none

module uart_fifo #(
    parameter integer AW = 6
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          wr_en,
    input  wire [7:0]    wr_data,
    output wire          full,
    input  wire          rd_en,
    output wire [7:0]    rd_data,
    output wire          empty,
    output wire [AW:0]   level
);
    reg [7:0]  mem [0:(1 << AW) - 1];
    reg [AW:0] wp = 0, rp = 0;

    assign level   = wp - rp;
    assign full    = level[AW];
    assign empty   = (wp == rp);

    // rd_data is mem[rp], out of a register: the memory is read one clock ahead, at
    // the place rp will have, and a byte written to that place in the same clock is
    // taken directly.  Same value on every clock as reading the memory at rp, without
    // the memory's read time in front of whatever uses the byte.
    wire          wr_go   = wr_en && !full;
    wire [AW:0]   rp_next = rst ? {(AW + 1){1'b0}} : (rd_en && !empty) ? rp + 1'b1 : rp;
    reg  [7:0]    head = 8'd0;
    assign rd_data = head;

    always @(posedge clk) begin
        if (wr_go)
            mem[wp[AW-1:0]] <= wr_data;
        head <= (wr_go && wp[AW-1:0] == rp_next[AW-1:0]) ? wr_data : mem[rp_next[AW-1:0]];
        if (rst) begin
            wp <= 0;
            rp <= 0;
        end else begin
            if (wr_go) wp <= wp + 1'b1;
            if (rd_en && !empty) rp <= rp + 1'b1;
        end
    end
endmodule


module uart_link #(
    parameter integer CLK_HZ           = 60000000,
    parameter integer BAUD_DEFAULT     = 115200,
    parameter integer RX_AW            = 6,        // receive FIFO: 64 bytes
    parameter integer TX_AW            = 6,        // transmit FIFO: 64 bytes
    parameter integer RTS_MARGIN       = 16,       // rts_n high when fewer bytes free
    parameter integer MIN_CLKS_PER_BIT = 8,
    parameter         MAKCU_SWITCH     = 1,
    parameter integer HOLD_TIMEOUT     = 600000    // 10 ms at 60 MHz
) (
    input  wire        clk,
    input  wire        rst,

    // pins (CH343 side, 3.3 V)
    input  wire        uart_rx,         // from CH343 TXD
    output reg         uart_tx,         // to CH343 RXD
    input  wire        uart_cts_n,      // from CH343 RTS#: low = FPGA may send
    output reg         uart_rts_n,      // to CH343 CTS#:   low = CH343 may send
    input  wire        cfg_flow,        // 1 = use RTS/CTS

    // bytes from the PC
    output wire [7:0]  rx_data,
    output wire        rx_valid,
    input  wire        rx_ready,

    // bytes to the PC
    input  wire [7:0]  tx_data,
    input  wire        tx_valid,
    output wire        tx_ready,

    // baud rate control
    input  wire        baud_set,
    input  wire [31:0] baud_value,
    input  wire        baud_reset,

    // status
    output reg  [31:0] cur_baud,
    output reg         baud_changed,    // one-clock pulse
    output reg         baud_err,        // one-clock pulse: a rate was refused
    output reg         err_overrun,     // one-clock pulse: a received byte was dropped
    output reg         err_frame,       // one-clock pulse: a stop bit was low
    output reg  [15:0] cnt_overrun,     // saturating
    output reg  [15:0] cnt_frame,       // saturating
    output wire [RX_AW:0] rx_level,
    output wire [TX_AW:0] tx_level
);
    localparam integer DW = 24;                         // divider: clocks per bit x 256
    localparam [39:0] NUM_BASE = CLK_HZ * 40'd256;
    localparam [39:0] DEF_DIV  = (NUM_BASE + BAUD_DEFAULT / 2) / BAUD_DEFAULT;
    localparam [DW:0] MIN_DIV  = MIN_CLKS_PER_BIT * 256;

    // ---------------------------------------------------------------- baud divider
    reg [DW-1:0] div = DEF_DIV[DW-1:0];

    reg          d_busy = 1'b0;
    reg  [5:0]   d_cnt;
    reg  [39:0]  d_num, d_quo;
    reg  [31:0]  d_den, d_rem;
    wire [32:0]  d_sh  = {d_rem, d_num[39]};
    wire         d_ge  = d_sh >= {1'b0, d_den};
    wire [39:0]  d_q1  = {d_quo[38:0], d_ge};

    wire         sw_req;                                // from the frame detector
    wire [31:0]  sw_baud;

    always @(posedge clk) begin
        baud_changed <= 1'b0;
        baud_err     <= 1'b0;
        if (rst || baud_reset) begin
            div          <= DEF_DIV[DW-1:0];
            cur_baud     <= BAUD_DEFAULT;
            d_busy       <= 1'b0;
            baud_changed <= baud_reset;
        end else if (d_busy) begin
            d_num <= {d_num[38:0], 1'b0};
            d_rem <= d_ge ? d_sh - {1'b0, d_den} : d_sh[31:0];
            d_quo <= d_q1;
            d_cnt <= d_cnt - 1'b1;
            if (d_cnt == 6'd1) begin
                d_busy <= 1'b0;
                if (d_den != 0 && d_q1 < (40'd1 << DW) && d_q1 >= MIN_DIV) begin
                    div          <= d_q1[DW-1:0];
                    cur_baud     <= d_den;
                    baud_changed <= 1'b1;
                end else begin
                    baud_err <= 1'b1;
                end
            end
            if (sw_req || baud_set)
                baud_err <= 1'b1;                       // one change at a time
        end else if (sw_req || baud_set) begin
            d_den  <= sw_req ? sw_baud : baud_value;
            d_num  <= NUM_BASE + ((sw_req ? sw_baud : baud_value) >> 1);
            d_rem  <= 32'd0;
            d_quo  <= 40'd0;
            d_cnt  <= 6'd40;
            d_busy <= 1'b1;
        end
    end

    // ---------------------------------------------------------------- input sync
    reg [1:0] rx_sync  = 2'b11;
    reg [1:0] cts_sync = 2'b11;
    always @(posedge clk) begin
        rx_sync  <= {rx_sync[0], uart_rx};
        cts_sync <= {cts_sync[0], uart_cts_n};
    end
    wire rx_s = rx_sync[1];

    // ---------------------------------------------------------------- receiver
    localparam R_IDLE = 2'd0, R_BITS = 2'd1, R_WAITHI = 2'd2;
    reg [1:0]    r_state = R_IDLE;
    reg [DW-1:0] r_div;
    reg [DW:0]   r_acc;
    reg [3:0]    r_bit;
    reg [7:0]    r_sh;
    reg          r_out_v;                               // one-clock pulse: r_sh is a byte
    wire [DW:0]  r_nxt  = r_acc + 9'd256;
    wire         r_tick = r_nxt >= {1'b0, r_div};

    always @(posedge clk) begin
        r_out_v   <= 1'b0;
        err_frame <= 1'b0;
        if (rst) begin
            r_state <= R_IDLE;
        end else case (r_state)
            R_IDLE: if (!rx_s) begin
                // first sample at the middle of the start bit; the input sync has
                // already taken two of those clocks
                r_div   <= div;
                r_acc   <= {1'b0, div[DW-1:1]} + 10'd512;
                r_bit   <= 4'd0;
                r_state <= R_BITS;
            end
            R_BITS: begin
                r_acc <= r_tick ? r_nxt - {1'b0, r_div} : r_nxt;
                if (r_tick) begin
                    r_bit <= r_bit + 1'b1;
                    if (r_bit == 4'd0) begin
                        if (rx_s) r_state <= R_IDLE;        // glitch, not a start bit
                    end else if (r_bit != 4'd9) begin
                        r_sh <= {rx_s, r_sh[7:1]};
                    end else if (rx_s) begin
                        r_out_v <= 1'b1;
                        r_state <= R_IDLE;
                    end else begin
                        err_frame <= 1'b1;                  // stop bit low (or a break)
                        r_state   <= R_WAITHI;
                    end
                end
            end
            default: if (rx_s) r_state <= R_IDLE;
        endcase
    end

    // ---------------------------------------------------------------- MAKCU frame
    // h_cnt bytes of a possible frame are held back.  On a mismatch or a timeout they are
    // replayed into the FIFO, one per clock (a byte takes at least 80 clocks to arrive,
    // so the replay is always finished before the next one).
    function [7:0] pfx;
        input [2:0] i;
        case (i)
            3'd0: pfx = 8'hDE;
            3'd1: pfx = 8'hAD;
            3'd2: pfx = 8'h05;
            3'd3: pfx = 8'h00;
            default: pfx = 8'hA5;
        endcase
    endfunction

    reg  [3:0]  h_cnt  = 4'd0;      // bytes held
    reg  [31:0] h_baud;             // bytes 5..8 of the frame
    reg  [3:0]  rel_n  = 4'd0;      // bytes to replay
    reg  [3:0]  rel_i  = 4'd0;
    reg  [7:0]  rel_b;              // a byte to pass on after the replay
    reg         rel_bv = 1'b0;
    reg  [31:0] rel_baud;     // h_baud as it was when the replay started
    reg  [19:0] h_timer;
    reg         sw_req_r = 1'b0;
    reg  [31:0] sw_baud_r;
    assign sw_req  = sw_req_r;
    assign sw_baud = sw_baud_r;

    reg        w_en;
    reg [7:0]  w_data;
    wire [7:0] rel_byte = (rel_i < 4'd5) ? pfx(rel_i[2:0])
                                         : rel_baud[8 * (rel_i - 4'd5) +: 8];

    always @(*) begin
        w_en   = 1'b0;
        w_data = rel_byte;
        if (!MAKCU_SWITCH) begin
            w_en   = r_out_v;
            w_data = r_sh;
        end else if (rel_i < rel_n) begin
            w_en   = 1'b1;
        end else if (rel_bv) begin
            w_en   = 1'b1;
            w_data = rel_b;
        end
    end

    always @(posedge clk) begin
        sw_req_r <= 1'b0;
        if (rst || !MAKCU_SWITCH) begin
            h_cnt  <= 4'd0;
            rel_n  <= 4'd0;
            rel_i  <= 4'd0;
            rel_bv <= 1'b0;
        end else begin
            if (rel_i < rel_n)  rel_i  <= rel_i + 1'b1;
            else if (rel_bv)    rel_bv <= 1'b0;

            if (h_cnt != 4'd0) h_timer <= h_timer + 1'b1;

            if (r_out_v) begin
                h_timer <= 20'd0;
                if (h_cnt >= 4'd5) begin
                    h_baud[8 * (h_cnt - 4'd5) +: 8] <= r_sh;
                    if (h_cnt == 4'd8) begin
                        sw_req_r  <= 1'b1;
                        sw_baud_r <= {r_sh, h_baud[23:0]};
                        h_cnt     <= 4'd0;
                    end else begin
                        h_cnt <= h_cnt + 1'b1;
                    end
                end else if (r_sh == pfx(h_cnt[2:0])) begin
                    h_cnt <= h_cnt + 1'b1;
                end else begin
                    // replay what was held, then this byte (unless it starts a new frame)
                    rel_n  <= h_cnt;
                    rel_i  <= 4'd0;
                    rel_baud <= h_baud;
                    rel_b  <= r_sh;
                    rel_bv <= (r_sh != 8'hDE) || (h_cnt == 4'd0);
                    h_cnt  <= (r_sh == 8'hDE && h_cnt != 4'd0) ? 4'd1 : 4'd0;
                end
            end else if (h_cnt != 4'd0 && h_timer == HOLD_TIMEOUT - 1) begin
                rel_n  <= h_cnt;
                rel_i  <= 4'd0;
                rel_baud <= h_baud;
                h_cnt  <= 4'd0;
            end
        end
    end

    // ---------------------------------------------------------------- receive FIFO
    wire rxf_full, rxf_empty;
    uart_fifo #(.AW(RX_AW)) u_rxf (
        .clk(clk), .rst(rst),
        .wr_en(w_en), .wr_data(w_data), .full(rxf_full),
        .rd_en(rx_ready), .rd_data(rx_data), .empty(rxf_empty), .level(rx_level));
    assign rx_valid = !rxf_empty;

    always @(posedge clk) begin
        err_overrun <= 1'b0;
        if (rst) begin
            cnt_overrun <= 16'd0;
            cnt_frame   <= 16'd0;
            uart_rts_n  <= 1'b1;
        end else begin
            if (w_en && rxf_full) begin
                err_overrun <= 1'b1;
                if (cnt_overrun != 16'hFFFF) cnt_overrun <= cnt_overrun + 1'b1;
            end
            if (err_frame && cnt_frame != 16'hFFFF) cnt_frame <= cnt_frame + 1'b1;
            uart_rts_n <= cfg_flow && ((1 << RX_AW) - rx_level < RTS_MARGIN);
        end
    end

    // ---------------------------------------------------------------- transmitter
    wire       txf_full, txf_empty;
    wire [7:0] txf_data;
    reg        t_busy = 1'b0;
    wire       t_load = !t_busy && !txf_empty && (!cfg_flow || !cts_sync[1]);
    uart_fifo #(.AW(TX_AW)) u_txf (
        .clk(clk), .rst(rst),
        .wr_en(tx_valid), .wr_data(tx_data), .full(txf_full),
        .rd_en(t_load), .rd_data(txf_data), .empty(txf_empty), .level(tx_level));
    assign tx_ready = !txf_full;

    reg [DW-1:0] t_div;
    reg [DW:0]   t_acc;
    reg [3:0]    t_bit;
    reg [9:0]    t_sh;
    wire [DW:0]  t_nxt  = t_acc + 9'd256;
    wire         t_tick = t_nxt >= {1'b0, t_div};

    initial uart_tx = 1'b1;
    always @(posedge clk) begin
        if (rst) begin
            t_busy  <= 1'b0;
            uart_tx <= 1'b1;
        end else if (t_load) begin
            t_busy  <= 1'b1;
            t_sh    <= {1'b1, txf_data, 1'b0};
            t_div   <= div;
            t_acc   <= 0;
            t_bit   <= 4'd0;
            uart_tx <= 1'b0;
        end else if (t_busy) begin
            t_acc <= t_tick ? t_nxt - {1'b0, t_div} : t_nxt;
            if (t_tick) begin
                t_bit <= t_bit + 1'b1;
                t_sh  <= {1'b1, t_sh[9:1]};
                uart_tx <= t_sh[1];
                if (t_bit == 4'd9) begin
                    t_busy  <= 1'b0;
                    uart_tx <= 1'b1;
                end
            end
        end
    end
endmodule

`default_nettype wire
