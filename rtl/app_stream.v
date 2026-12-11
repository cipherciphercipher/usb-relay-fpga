// app_stream.v  -  the app0 lane: the relay's state and the reports that pass, as frames
// for the PC program (docs/APPS.md, frame version 1).
//
//   A5 5A type len payload[len] crc8        crc8: poly 0x07, init 0, over type..payload
//
// To the PC:   HELLO, EPTABLE, LAYOUT, CONFIG, COUNTERS when asked for (GET), HELLO also
//              about once a second and when something changed; with the stream on, a
//              REPORT for every report a host took, with an ADD in front of it when the
//              relay changed or made that report.
// From the PC: GET, STREAM, SET.
//
// Reports come from two places, depending on the speed the relay runs at:
//
//   high speed       x_* from hid_add_input: the bytes as the host gets them (after
//                    anything was added), kept when the host ACKs
//   full, low speed  r_* from usb_parser: the device's bytes, kept when the packet was
//                    good and not a repeat.  Nothing is added at these speeds.
//
// A report's bytes go into a byte FIFO as they pass; what is known at its end (length,
// entry, time, what was added) goes into a second FIFO, one word per report.  A report
// that does not fit is dropped whole and counted.
//
// Frames share the serial port with km.* text (ctrl_link.v).  tx_mid is high from a
// frame's first byte to its last, so that nothing else is put inside it.
//
// STATUS: simulated (sim/test_app_stream.py).  Never run on hardware.

`default_nettype none

module app_stream #(
    parameter integer T_US     = 60,            // clocks per microsecond
    parameter integer HELLO_US = 1000000,       // HELLO this often
    parameter [15:0]  FW       = 16'h0001,
    parameter integer AW       = 11,            // byte FIFO: 2048 bytes
    parameter integer MW       = 6              // 64 reports
) (
    input  wire         clk,
    input  wire         rst,

    // frame bytes from the PC, after the "A5 5A"; f_done ends the frame
    input  wire         f_valid,
    input  wire [7:0]   f_data,
    output reg          f_done,

    // bytes to the PC
    output reg  [7:0]   tx_data,
    output reg          tx_valid,
    input  wire         tx_ready,
    output reg          tx_mid,

    // high speed: reports as the host gets them
    input  wire         hs,             // the relay runs at high speed
    input  wire         x_start,        // a report packet begins ...
    input  wire [2:0]   x_slot,         //   on this endpoint-table entry
    input  wire         x_byte,         // a byte of it (the last two are its CRC)
    input  wire [7:0]   x_data,
    input  wire         x_commit,       // the host ACKed it
    input  wire         x_mod,          //   and it was changed or made by the relay:
    input  wire         x_synth,        //   made
    input  wire [15:0]  x_dx,
    input  wire [15:0]  x_dy,
    input  wire [7:0]   x_wh,
    input  wire [4:0]   x_btn,

    // full / low speed: the parser's live report stream
    input  wire         r_byte,
    input  wire [7:0]   r_data,
    input  wire [5:0]   r_idx,
    input  wire [1:0]   r_kind,
    input  wire [2:0]   r_slot,
    input  wire         r_end,
    input  wire         r_ok,

    // state to report
    input  wire [191:0] ep_table,
    input  wire         desc_valid,     // strobe: mouse_map was written
    input  wire [53:0]  mouse_map,
    input  wire [39:0]  stats,          // {FIFO overflow, NAKs[6:0], repeats, bad, packets[15:0]}
    input  wire [3:0]   sel_m,          // {chosen, entry}: the mouse input is added to

    // settings
    output reg          cfg_add,        // adding input allowed
    output reg  [13:0]  cfg_step,       // most counts added to one report, per axis
    output reg          sel_set,        // strobe: choose the mouse
    output reg  [3:0]   sel_val
);
    localparam [7:0] T_HELLO = 8'h01, T_EPTABLE = 8'h02, T_LAYOUT = 8'h03, T_CONFIG = 8'h04,
                     T_REPORT = 8'h10, T_ADD = 8'h11, T_COUNTERS = 8'h20,
                     T_GET = 8'h30, T_STREAM = 8'h31, T_SET = 8'h32;
    localparam [7:0] PROTO = 8'd1;

    function [7:0] crc8;
        input [7:0] c;
        input [7:0] d;
        integer n;
        reg [7:0] x;
        begin
            x = c ^ d;
            for (n = 0; n < 8; n = n + 1)
                x = x[7] ? ((x << 1) ^ 8'h07) : (x << 1);
            crc8 = x;
        end
    endfunction

    // ---------------------------------------------------------------- time
    reg [7:0]  us_div;
    reg [31:0] t_us;
    reg [20:0] hello_t;
    reg        hello_tick;
    always @(posedge clk) begin
        hello_tick <= 1'b0;
        if (rst) begin
            us_div <= 8'd0;  t_us <= 32'd0;  hello_t <= 21'd0;
        end else if (us_div == T_US - 1) begin
            us_div <= 8'd0;
            t_us   <= t_us + 32'd1;
            if (hello_t == HELLO_US - 1) begin
                hello_t    <= 21'd0;
                hello_tick <= 1'b1;
            end else
                hello_t <= hello_t + 21'd1;
        end else
            us_div <= us_div + 8'd1;
    end

    // ---------------------------------------------------------------- frames from the PC
    reg [1:0]  rs;                      // 0 type, 1 length, 2 payload, 3 crc
    reg [7:0]  r_type, r_len, r_n, r_crc;
    reg [7:0]  rp [0:4];
    reg        got;                     // pulse: a good frame is in r_type / rp
    wire [31:0] set_v = {rp[4], rp[3], rp[2], rp[1]};
    always @(posedge clk) begin
        f_done <= 1'b0;
        got    <= 1'b0;
        if (rst) begin
            rs <= 2'd0;
        end else if (f_valid && !f_done) begin
            case (rs)
            2'd0: begin r_type <= f_data;  r_crc <= crc8(8'd0, f_data);  rs <= 2'd1; end
            2'd1: begin
                      r_len <= f_data;  r_n <= 8'd0;  r_crc <= crc8(r_crc, f_data);
                      rs <= (f_data == 8'd0) ? 2'd3 : 2'd2;
                  end
            2'd2: begin
                      if (r_n < 8'd5) rp[r_n[2:0]] <= f_data;
                      r_crc <= crc8(r_crc, f_data);
                      r_n   <= r_n + 8'd1;
                      if (r_n + 8'd1 == r_len) rs <= 2'd3;
                  end
            default: begin
                      rs     <= 2'd0;
                      f_done <= 1'b1;
                      got    <= f_data == r_crc;
                  end
            endcase
        end
    end

    // ---------------------------------------------------------------- settings, what to send
    reg         cfg_stream;
    reg  [31:0] gen;
    reg         p_hello, p_ep, p_lay, p_cfg, p_cnt;
    reg         c_hello, c_ep, c_lay, c_cfg, c_cnt;     // served: from the sender
    reg  [191:0] ep_q;
    reg         ep_hold;                // the sender is reading ep_q
    reg  [3:0]  sel_q;
    wire        changed = (ep_table != ep_q && !ep_hold) || desc_valid || sel_m != sel_q;

    always @(posedge clk) begin
        sel_set <= 1'b0;
        if (rst) begin
            cfg_stream <= 1'b0;  cfg_add <= 1'b1;  cfg_step <= 14'd16383;
            gen <= 32'd1;
            p_hello <= 1'b1;  p_ep <= 1'b0;  p_lay <= 1'b0;  p_cfg <= 1'b0;  p_cnt <= 1'b0;
            ep_q <= 192'd0;  sel_q <= 4'd0;
        end else begin
            if (c_hello) p_hello <= 1'b0;
            if (c_ep)    p_ep    <= 1'b0;
            if (c_lay)   p_lay   <= 1'b0;
            if (c_cfg)   p_cfg   <= 1'b0;
            if (c_cnt)   p_cnt   <= 1'b0;
            if (hello_tick) p_hello <= 1'b1;
            if (!ep_hold) ep_q <= ep_table;
            sel_q <= sel_m;
            if (changed) begin
                gen     <= gen + 32'd1;
                p_hello <= 1'b1;
            end
            if (got) begin
                case (r_type)
                T_GET: if (r_len == 8'd1)
                    case (rp[0])
                    T_HELLO:    p_hello <= 1'b1;
                    T_EPTABLE:  p_ep    <= 1'b1;
                    T_LAYOUT:   p_lay   <= 1'b1;
                    T_CONFIG:   p_cfg   <= 1'b1;
                    T_COUNTERS: p_cnt   <= 1'b1;
                    default: ;
                    endcase
                T_STREAM: if (r_len == 8'd1) cfg_stream <= rp[0] != 8'd0;
                T_SET: if (r_len == 8'd5) begin
                    case (rp[0])
                    8'd1: cfg_stream <= set_v != 32'd0;
                    8'd2: cfg_add    <= set_v != 32'd0;
                    8'd3: cfg_step   <= (set_v > 32'd16383) ? 14'd16383 : set_v[13:0];
                    8'd4: begin
                              sel_set <= 1'b1;
                              sel_val <= (set_v < 32'd8) ? {1'b1, set_v[2:0]} : 4'd0;
                          end
                    default: ;
                    endcase
                    gen     <= gen + 32'd1;
                    p_hello <= 1'b1;
                end
                default: ;
                endcase
            end
        end
    end

    // ---------------------------------------------------------------- reports in
    reg  [7:0]      bmem [0:(1<<AW)-1];
    reg  [90:0]     mmem [0:(1<<MW)-1];
    reg  [AW-1:0]   wp, wp_t, rp_b;     // committed, being written, read
    reg  [MW-1:0]   m_wp, m_rp;
    reg  [7:0]      bq;
    reg  [90:0]     mq;
    reg  [6:0]      w_len;
    reg  [2:0]      w_slot;
    reg  [1:0]      w_kind;
    reg  [31:0]     w_t;
    reg             w_open, w_bad;
    reg  [7:0]      n_drop;

    wire            in_start  = hs ? x_start : (r_byte && r_idx == 6'd0);
    wire            in_byte   = hs ? x_byte  : r_byte;
    wire [7:0]      in_data   = hs ? x_data  : r_data;
    wire            in_commit = hs ? x_commit : (r_end && r_ok);
    wire [2:0]      in_slot   = hs ? x_slot : r_slot;
    wire [1:0]      in_kind   = hs ? ep_q[24*x_slot + 20 +: 2] : r_kind;
    wire [1:0]      trim      = hs ? 2'd2 : 2'd0;

    wire [AW-1:0]   w_at   = in_start ? wp : wp_t;
    wire            b_full = (w_at + {{(AW-1){1'b0}}, 1'b1}) == rp_b;
    wire            m_full = (m_wp + {{(MW-1){1'b0}}, 1'b1}) == m_rp;
    wire [6:0]      c_len  = w_len - {5'd0, trim};

    always @(posedge clk) begin
        if (in_byte && !b_full) bmem[w_at] <= in_data;
        bq <= bmem[rp_b];
        mq <= mmem[m_rp];
    end

    always @(posedge clk) begin
        if (rst || !cfg_stream) begin
            wp <= rp_b;  wp_t <= rp_b;  m_wp <= m_rp;
            w_open <= 1'b0;  w_bad <= 1'b0;
            if (rst) n_drop <= 8'd0;
        end else begin
            if (in_start) begin
                w_open <= 1'b1;  w_bad <= 1'b0;
                w_len  <= 7'd0;  wp_t <= wp;
                w_slot <= in_slot;  w_kind <= in_kind;  w_t <= t_us;
            end
            if (in_byte && (w_open || in_start)) begin
                if (b_full || (!in_start && w_len == 7'd127))
                    w_bad <= 1'b1;
                else begin
                    wp_t  <= w_at + {{(AW-1){1'b0}}, 1'b1};
                    w_len <= (in_start ? 7'd0 : w_len) + 7'd1;
                end
            end
            if (!hs && r_end && !r_ok) w_open <= 1'b0;
            if (in_commit && w_open) begin
                w_open <= 1'b0;
                if (w_bad || m_full || w_len < {5'd0, trim} || c_len > 7'd64) begin
                    if (n_drop != 8'hFF) n_drop <= n_drop + 8'd1;
                end else begin
                    wp   <= wp_t - {{(AW-2){1'b0}}, trim};
                    m_wp <= m_wp + {{(MW-1){1'b0}}, 1'b1};
                    mmem[m_wp] <= {hs && x_mod && x_synth, hs && x_mod, x_btn, x_wh, x_dy, x_dx,
                                   w_t, w_kind, w_slot, c_len};
                end
            end
        end
    end

    // ---------------------------------------------------------------- frames out
    localparam [3:0] S_IDLE = 4'd0, S_PICK = 4'd1, S_REC0 = 4'd2, S_REC1 = 4'd3, S_MAKE = 4'd4,
                     S_SEND = 4'd5, S_GAP = 4'd6, S_NEXT = 4'd7, S_SKIP = 4'd8, S_LAY = 4'd9;
    reg  [3:0]  ss;
    reg  [2:0]  ph;                     // 0 A5, 1 5A, 2 type, 3 length, 4 payload, 5 crc
    reg  [7:0]  o_type, o_len, o_i, o_crc;
    reg  [15:0] seq;
    reg  [90:0] rec;
    reg         rec_add;                // the ADD of this record has gone, its REPORT is next
    reg  [3:0]  ep_e, lay_e;
    reg  [2:0]  ep_s;
    reg  [3:0]  ep_n;

    wire [6:0]  rec_len  = rec[6:0];
    wire [2:0]  rec_slot = rec[9:7];
    wire [1:0]  rec_kind = rec[11:10];
    wire [31:0] rec_t    = rec[43:12];
    wire [15:0] rec_dx   = rec[59:44];
    wire [15:0] rec_dy   = rec[75:60];
    wire [7:0]  rec_wh   = rec[83:76];
    wire [4:0]  rec_btn  = rec[88:84];
    wire        rec_mod  = rec[89];
    wire        rec_syn  = rec[90];

    wire [23:0] ent      = ep_q[24*ep_e[2:0] +: 24];
    wire [23:0] lent     = ep_q[24*lay_e[2:0] +: 24];
    wire        lay_here = lent[23] && lent[21:20] == 2'd2 && mouse_map[0];
    integer     k;
    reg  [3:0]  n_valid;
    always @(*) begin
        n_valid = 4'd0;
        for (k = 0; k < 8; k = k + 1)
            n_valid = n_valid + {3'd0, ep_q[24*k + 23]};
    end

    // layout fields: byte offset and width in bits, as hid_desc.v worked them out
    wire [5:0]  f_off = (o_i < 8'd4)  ? mouse_map[14:9]  : (o_i < 8'd7)  ? mouse_map[25:20] :
                        (o_i < 8'd10) ? mouse_map[36:31] : mouse_map[47:42];
    wire [4:0]  f_w   = (o_i < 8'd4)  ? mouse_map[19:15] : (o_i < 8'd7)  ? mouse_map[30:26] :
                        (o_i < 8'd10) ? mouse_map[41:37] : mouse_map[52:48];
    // a 12-bit Y is the second of a packed pair: it starts four bits into its byte
    wire        f_y12 = o_i >= 8'd7 && o_i < 8'd10 && f_w == 5'd12;
    wire [15:0] f_bit = {7'd0, f_off, f_y12 ? 3'd4 : 3'd0};
    reg  [1:0]  f_sub;                  // 0 offset low, 1 offset high, 2 width
    always @(*)
        case (o_i)
        8'd1, 8'd4, 8'd7, 8'd10: f_sub = 2'd0;
        8'd2, 8'd5, 8'd8, 8'd11: f_sub = 2'd1;
        default:                 f_sub = 2'd2;
        endcase

    wire [15:0] queue = {{(16-AW){1'b0}}, wp - rp_b};
    wire [7:0]  ovf   = (stats[39] && n_drop == 8'd0) ? 8'd1 : n_drop;
    reg  [31:0] cfg_word;
    always @(*)
        case (o_i[4:0] / 5'd5)
        5'd0:    cfg_word = {31'd0, cfg_stream};
        5'd1:    cfg_word = {31'd0, cfg_add};
        5'd2:    cfg_word = {18'd0, cfg_step};
        default: cfg_word = sel_m[3] ? {29'd0, sel_m[2:0]} : 32'd8;
        endcase
    wire [2:0]  cfg_sub = o_i[4:0] % 5'd5;

    reg  [7:0]  pay;
    always @(*) begin
        pay = 8'd0;
        case (o_type)
        T_HELLO:
            case (o_i)
            8'd0: pay = PROTO;
            8'd1: pay = FW[7:0];
            8'd2: pay = FW[15:8];
            8'd3: pay = gen[7:0];
            8'd4: pay = gen[15:8];
            8'd5: pay = gen[23:16];
            default: pay = gen[31:24];
            endcase
        T_EPTABLE:
            if (o_i == 8'd0) pay = {4'd0, ep_n};
            else case (ep_s)
            3'd0: pay = {5'd0, ep_e[2:0]};
            3'd1: pay = {1'b0, ent[19:13]};
            3'd2: pay = {4'd0, ent[12:9]};
            3'd3: pay = {6'd0, ent[21:20]};
            default: pay = {7'd0, ent[22]};
            endcase
        T_LAYOUT:
            if (o_i == 8'd0) pay = {5'd0, lay_e[2:0]};
            else if (o_i == 8'd13) pay = mouse_map[8:1];   // the mouse's report ID, 0 = none
            else pay = (f_sub == 2'd0) ? f_bit[7:0] : (f_sub == 2'd1) ? f_bit[15:8] : {3'd0, f_w};
        T_CONFIG:
            case (cfg_sub)
            3'd0: pay = {5'd0, o_i[4:0] / 5'd5} + 8'd1;
            3'd1: pay = cfg_word[7:0];
            3'd2: pay = cfg_word[15:8];
            3'd3: pay = cfg_word[23:16];
            default: pay = cfg_word[31:24];
            endcase
        T_COUNTERS:
            case (o_i)
            8'd0: pay = stats[7:0];
            8'd1: pay = stats[15:8];
            8'd2: pay = stats[23:16];
            8'd3: pay = stats[31:24];
            8'd4: pay = {1'b0, stats[38:32]};
            8'd5: pay = ovf;
            8'd6: pay = queue[7:0];
            default: pay = queue[15:8];
            endcase
        T_ADD:
            case (o_i)
            8'd0: pay = seq[7:0];
            8'd1: pay = seq[15:8];
            8'd2: pay = rec_dx[7:0];
            8'd3: pay = rec_dx[15:8];
            8'd4: pay = rec_dy[7:0];
            8'd5: pay = rec_dy[15:8];
            8'd6: pay = rec_wh;
            8'd7: pay = {3'd0, rec_btn};
            default: pay = {7'd0, rec_syn};
            endcase
        T_REPORT:
            case (o_i)
            8'd0: pay = {5'd0, rec_slot};
            8'd1: pay = {6'd0, rec_kind};
            8'd2: pay = seq[7:0];
            8'd3: pay = seq[15:8];
            8'd4: pay = rec_t[7:0];
            8'd5: pay = rec_t[15:8];
            8'd6: pay = rec_t[23:16];
            8'd7: pay = rec_t[31:24];
            default: pay = bq;
            endcase
        default: ;
        endcase
    end

    wire [7:0] ob = (ph == 3'd0) ? 8'hA5 : (ph == 3'd1) ? 8'h5A : (ph == 3'd2) ? o_type :
                    (ph == 3'd3) ? o_len : (ph == 3'd4) ? pay : o_crc;

    always @(posedge clk) begin
        c_hello <= 1'b0;  c_ep <= 1'b0;  c_lay <= 1'b0;  c_cfg <= 1'b0;  c_cnt <= 1'b0;
        if (rst) begin
            ss <= S_IDLE;  tx_valid <= 1'b0;  tx_mid <= 1'b0;  ep_hold <= 1'b0;
            rp_b <= {AW{1'b0}};  m_rp <= {MW{1'b0}};  seq <= 16'd0;  rec_add <= 1'b0;
            lay_e <= 4'd0;
        end else case (ss)
        S_IDLE: begin
            tx_mid <= 1'b0;
            ph     <= 3'd0;
            o_i    <= 8'd0;
            if (!cfg_stream) rec_add <= 1'b0;           // the FIFOs are emptied by the writer
            if (rec_add && cfg_stream) begin            // REPORT after its ADD
                o_type <= T_REPORT;  o_len <= {1'b0, rec_len} + 8'd8;
                rec_add <= 1'b0;
                ss <= S_MAKE;
            end else if (p_hello || p_ep || p_lay || p_cfg || p_cnt)
                ss <= S_PICK;
            else if (cfg_stream && m_rp != m_wp)
                ss <= S_REC0;
        end
        S_PICK: begin
            ss <= S_MAKE;
            if (p_hello) begin
                o_type <= T_HELLO;  o_len <= 8'd7;  c_hello <= 1'b1;
            end else if (p_ep) begin
                o_type <= T_EPTABLE;  o_len <= 8'd1 + {4'd0, n_valid} + {2'd0, n_valid, 2'd0};
                ep_n <= n_valid;  ep_e <= 4'd0;  ep_s <= 3'd0;  ep_hold <= 1'b1;
                c_ep <= 1'b1;
            end else if (p_lay) begin
                ss <= S_LAY;
            end else if (p_cfg) begin
                o_type <= T_CONFIG;  o_len <= 8'd20;  c_cfg <= 1'b1;
            end else begin
                o_type <= T_COUNTERS;  o_len <= 8'd8;  c_cnt <= 1'b1;
            end
        end
        S_LAY: begin                    // next mouse entry, or the empty frame that ends the set
            o_type <= T_LAYOUT;
            if (lay_e[3]) begin
                o_len <= 8'd0;  c_lay <= 1'b1;  ss <= S_MAKE;
            end else if (lay_here) begin
                o_len <= 8'd14;  ss <= S_MAKE;
            end else
                lay_e <= lay_e + 4'd1;
        end
        S_REC0: ss <= S_REC1;           // mq settles
        S_REC1: begin
            rec <= mq;
            if (mq[89]) begin
                o_type <= T_ADD;  o_len <= 8'd9;  rec_add <= 1'b1;
            end else begin
                o_type <= T_REPORT;  o_len <= {1'b0, mq[6:0]} + 8'd8;
            end
            ss <= S_MAKE;
        end
        S_MAKE: begin
            tx_data  <= ob;
            tx_valid <= 1'b1;
            if (ph == 3'd2)                     o_crc <= crc8(8'd0, ob);
            else if (ph == 3'd3 || ph == 3'd4)  o_crc <= crc8(o_crc, ob);
            ss <= S_SEND;
        end
        S_SEND: if (tx_ready) begin
            tx_valid <= 1'b0;
            tx_mid   <= 1'b1;
            ss       <= S_GAP;
            case (ph)
            3'd3: ph <= (o_len == 8'd0) ? 3'd5 : 3'd4;
            3'd4: begin
                      if (o_type == T_REPORT && o_i >= 8'd8)
                          rp_b <= rp_b + {{(AW-1){1'b0}}, 1'b1};
                      if (o_type == T_EPTABLE && o_i != 8'd0) begin
                          ep_s <= (ep_s == 3'd4) ? 3'd0 : ep_s + 3'd1;
                          if (ep_s == 3'd4) ep_e <= ep_e + 4'd1;
                      end
                      o_i <= o_i + 8'd1;
                      if (o_i + 8'd1 == o_len) ph <= 3'd5;
                  end
            3'd5: ss <= S_NEXT;
            default: ph <= ph + 3'd1;
            endcase
        end
        S_GAP: ss <= (o_type == T_EPTABLE && ph == 3'd4) ? S_SKIP : S_MAKE;
        S_SKIP:                         // on to an entry that is in use
            if (o_i == 8'd0 || ep_s != 3'd0 || ep_e[3] || ent[23]) ss <= S_MAKE;
            else ep_e <= ep_e + 4'd1;
        S_NEXT: begin
            tx_mid  <= 1'b0;
            ep_hold <= 1'b0;
            ss      <= S_IDLE;
            if (o_type == T_REPORT) begin
                seq  <= seq + 16'd1;
                m_rp <= m_rp + {{(MW-1){1'b0}}, 1'b1};
            end
            if (o_type == T_LAYOUT) lay_e <= lay_e[3] ? 4'd0 : lay_e + 4'd1;
        end
        default: ss <= S_IDLE;
        endcase
    end
endmodule

`default_nettype wire
