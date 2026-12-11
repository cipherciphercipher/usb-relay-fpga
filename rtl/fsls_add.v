// fsls_add.v  -  adding mouse input to a full / low-speed device plugged straight in
//
// Runs on clk60 (five clocks per full-speed bit) beside fsls_repeater, which switches
// the device -> host stream over to it when told to.  After an IN token to the
// mouse's endpoint, with something to add, the device's answer is not copied line by
// line: it is decoded to bits, changed, and sent again with its own NRZI and bit
// stuffing.  Every other packet is copied as before.
//
// The changed packet can need fewer stuffed bits than the device's, so the copy has to
// start some bits behind.  Two time-outs of 16 bit times limit how far:
//   the host waiting for the answer    start no later than T_TURN after its token
//   the device waiting for the ACK     no more than LAG bits behind the device
// If the head start ever runs out the host sees a bad packet, and the next report is
// passed unchanged so the device's resend gets through.  It runs out when the changed
// report has 6 or more stuffed bits fewer than the device's at full speed, 7 or more at
// low speed (a report that is nearly all ones, changed to nearly all zeros).  A device that did miss the ACK
// sends the report again with the same DATA0/DATA1; nothing is added to that one,
// because the host will throw it away.
//
// Bits arrive lowest first, so adding to a field is a one-bit adder with a carry.  The
// CRC16 sent is the device's CRC XOR the CRC (from 0) of the bits that were changed, so
// a report damaged on the way from the device stays damaged.
//
// Idle mouse.  A mouse that is not moving answers NAK.  With something to add, the NAK
// is replaced by a report made here: the report ID, the mouse's last real button byte,
// every other field 0, and what is added.  No time is written into this: the relay
// measures it on the bus.
//   frame length   from one SOF to the next (low speed: keep-alive to keep-alive)
//   report time    IN token to ACK, of the mouse's own last report
// One report at most is made per frame, and only if one and a half report times are
// left before the next SOF is due.
//
// The host then expects the other DATA0/DATA1 from the next report than the mouse will
// send, so `flip` makes every later report of that endpoint pass through here with its
// PID swapped, until a request that puts the toggle back (SET_CONFIGURATION,
// SET_INTERFACE, CLEAR_FEATURE to the endpoint).  The host's ACK for a made report
// reaches the mouse, which ignores a handshake it is not waiting for.  If that ACK is
// lost on its way, the two sides are back in step after one report the host throws away.
//
// Not covered: keyboards; saturation (a sum that does not fit the field wraps);
// blocking one direction of an axis.
//
// cfg (from hid_add_input, clk60; only `want`, `moving`, `usable`, `len` and the buttons
// are looked at before the take has had microseconds to settle):
//   [0] want  [7:1] report length  [11:8] endpoint  [18:12] address  [26:19] report ID
//   [32:27] button byte  [37:33] buttons  [43:38] x byte  [48:44] x width
//   [54:49] y byte  [59:55] y width  [65:60] wheel byte  [70:66] wheel width
//   [86:71] take x  [102:87] take y  [118:103] take wheel
//   [123:119] buttons on  [128:124] buttons off  [134:129] axis lock
//   [135] movement is waiting  [136] the mouse can be added to
//   [142:137] horizontal scroll byte  [143] the mouse has one  [151:144] take scroll
// ev: each bit toggles once per event:  [0] a take is needed  [1] host ACKed  [2] lost

`default_nettype none

module fsls_add #(
    parameter integer T_TURN    = 13,
    parameter integer LAG       = 7
) (
    input  wire         clk,            // clk60
    input  wire         rst,            // also while the repeater is off
    input  wire         ls,
    input  wire         st_down,        // a host burst is being repeated   } from the
    input  wire         st_up,          // a device burst is being repeated } repeater,
    input  wire         h_dat,          // the two lines it is copying      } clk_fast
    input  wire         h_se0,
    input  wire         d_dat,
    input  wire         d_se0,

    input  wire [151:0] cfg,
    output reg  [2:0]   ev,

    output reg          use_o,          // send o_dat / o_se0 to the host, not the device's line
    output reg          o_dat,
    output reg          o_se0
);
    localparam [7:0] PID_IN = 8'h69, PID_DATA0 = 8'hC3, PID_DATA1 = 8'h4B, PID_ACK = 8'hD2,
                     PID_SOF = 8'hA5, PID_SETUP = 8'h2D;
    localparam [6:0] NAK_REST = 7'h2D;      // a NAK (5A) without its first bit
    localparam integer P_FS = 5;            // clocks per bit
    localparam integer P_LS = 40;

    reg [1:0] down_r, up_r, h_dat_r, h_se0_r, d_dat_r, d_se0_r;
    always @(posedge clk) begin
        down_r  <= {down_r[0], st_down};
        up_r    <= {up_r[0], st_up};
        h_dat_r <= {h_dat_r[0], h_dat};
        h_se0_r <= {h_se0_r[0], h_se0};
        d_dat_r <= {d_dat_r[0], d_dat};
        d_se0_r <= {d_se0_r[0], d_se0};
    end
    wire down    = down_r[1],  up      = up_r[1];
    wire h_dat_s = h_dat_r[1], h_se0_s = h_se0_r[1];
    wire d_dat_s = d_dat_r[1], d_se0_s = d_se0_r[1];

    wire [6:0]  c_len   = cfg[7:1];
    wire [3:0]  c_ep    = cfg[11:8];
    wire [6:0]  c_addr  = cfg[18:12];
    wire [7:0]  c_id    = cfg[26:19];
    wire [5:0]  c_boff  = cfg[32:27];
    wire [4:0]  c_bn    = cfg[37:33];
    wire [5:0]  c_xoff  = cfg[43:38];
    wire [4:0]  c_xw    = cfg[48:44];
    wire [5:0]  c_yoff  = cfg[54:49];
    wire [4:0]  c_yw    = cfg[59:55];
    wire [5:0]  c_woff  = cfg[65:60];
    wire [4:0]  c_ww    = cfg[70:66];
    wire [15:0] c_tx    = cfg[86:71];
    wire [15:0] c_ty    = cfg[102:87];
    wire [15:0] c_tw    = cfg[118:103];
    wire [4:0]  c_bset  = cfg[123:119];
    wire [4:0]  c_bclr  = cfg[128:124];
    wire [5:0]  c_lock  = cfg[134:129];
    wire [5:0]  c_poff  = cfg[142:137];     // horizontal scroll: its byte,
    wire        c_pok   = cfg[143];         //   whether the mouse has one,
    wire [7:0]  c_tp    = cfg[151:144];     //   what to add to it

    // A button change the host has not had yet.  It needs a report even when nothing
    // is added any more (a release); a button that is only held does not.
    reg [9:0] btn_put, btn_had;         // in the report on its way / in the last one ACKed
    reg       dirty;
    reg       go_s;                     // a report of the mouse needs changing
    reg       make_s;                   // a report is needed even if the mouse has none
    reg       len_ok;
    always @(posedge clk) begin
        dirty  <= cfg[136] && c_bn != 5'd0 && {c_bset, c_bclr} != btn_had;
        go_s   <= cfg[0] || dirty;
        make_s <= cfg[135] || dirty;
        len_ok <= c_len != 7'd0 && c_len <= 7'd64;
    end

    // ---- host side: the IN token before the report, the handshake after it
    wire       h_stb;
    wire [1:0] h_kind;
    wire [7:0] h_byte;
    fsls_rx #(.FAST_MULT(1)) u_rx_h (
        .clk(clk), .rst(rst), .ls(ls), .on(down), .dat(h_dat_s), .se0(h_se0_s), .dir(1'b0),
        .ev_stb(h_stb), .ev_kind(h_kind), .ev_dir(), .ev_data(h_byte),
        .bit_stb(), .bit_val(), .bit_end()
    );

    // ---- frame length, measured.  Full speed marks a frame with an SOF packet, low
    // speed with a keep-alive: SE0 with no packet in front of it.
    reg  burst;                                 // this host burst has left idle
    wire h_busy = down && (h_se0_s || h_dat_s == ls);
    always @(posedge clk) burst <= down && (burst || h_busy);
    wire sof = ls ? (h_busy && !burst && h_se0_s)
                  : (h_stb && h_kind == 2'd1 && h_byte == PID_SOF);

    reg [16:0] t_frm;                           // since the last SOF; bit 16: too long
    reg [16:0] frm;                             // length of the last whole frame
    reg        sof_seen, frm_ok;
    always @(posedge clk) begin
        if (sof)              t_frm <= 17'd0;
        else if (!t_frm[16])  t_frm <= t_frm + 17'd1;
        if (rst) begin
            sof_seen <= 1'b0;  frm_ok <= 1'b0;
        end else if (sof) begin
            sof_seen <= 1'b1;
            if (sof_seen && !t_frm[16]) begin
                frm    <= t_frm;
                frm_ok <= 1'b1;
            end
        end
    end

    // is there room for a report before the next SOF?
    reg [14:0] x_tmr;                           // since the IN token; bit 14: too long
    reg [15:0] need;                            // 1.5 x the last report, token to ACK
    reg [16:0] ends;
    reg        room;
    always @(posedge clk) begin
        ends <= t_frm + {1'b0, need};
        room <= frm_ok && !t_frm[16] && ends < frm;
    end

    reg       is_in, pend, good, sent;
    reg       only_b;                           // a resend that carries only button bits
    reg       ours;                             // the last token was an IN to the mouse
    reg       skip;                             // the last changed report was not ACKed
    reg       got, got_tog;                     // device's answer was data, and which
    reg       acked, acked_tog;                 // the toggle of the last report ACKed
    reg       flip;                             // host and mouse toggles differ
    reg       may_make;                         // a NAK to this poll may be replaced
    reg       made;                             //   and was
    reg       made_frame;                       // one has been made in this frame
    reg       have_rep;                         // a real report has been ACKed
    reg       rid_ok;                           // the mouse's last answer had our report ID
    reg       cut;                              // the NAK being replaced turned out a STALL
    reg       su_tok, su_dat, su_clr;           // a SETUP packet from the host
    reg [2:0] nb;
    reg [7:0] b1, b2;
    wire      nak_start;
    wire      ep_in  = h_byte[7] && h_byte[3:0] == c_ep;
    // a PID right after a report that fails its own check can only be the lost ACK
    wire      h_ackd = h_byte == PID_ACK || h_byte[3:0] != ~h_byte[7:4];
    // requests that put the endpoint's toggle back to DATA0
    wire      su_hit = h_stb && h_kind == 2'd0 && su_dat &&
                       ((nb == 3'd1 && b1 == 8'h00 && h_byte == 8'h09) ||     // SET_CONFIGURATION
                        (nb == 3'd1 && b1 == 8'h01 && h_byte == 8'h0B) ||     // SET_INTERFACE
                        (nb == 3'd4 && su_clr && ep_in));                     // CLEAR_FEATURE
    initial ev = 3'd0;                          // toggles: never reset
    always @(posedge clk) begin
        if (!x_tmr[14]) x_tmr <= x_tmr + 15'd1;
        if (sof)        made_frame <= 1'b0;
        if (nak_start)  made_frame <= 1'b1;
        if (rst) begin
            use_o <= 1'b0;  is_in <= 1'b0;  pend <= 1'b0;  skip <= 1'b0;  nb <= 3'd0;
            ours  <= 1'b0;  acked <= 1'b0;  flip <= 1'b0;  may_make <= 1'b0;  only_b <= 1'b0;
            have_rep <= 1'b0;  su_tok <= 1'b0;  su_dat <= 1'b0;  made_frame <= 1'b0;
            btn_had <= 10'd0;
        end else if (h_stb) begin
            if (h_kind == 2'd1) begin                   // PID
                is_in  <= h_byte == PID_IN;
                su_tok <= h_byte == PID_SETUP;
                su_dat <= su_tok && h_byte == PID_DATA0;
                su_clr <= 1'b0;
                nb     <= 3'd0;
                use_o  <= 1'b0;
                ours   <= 1'b0;
                may_make <= 1'b0;
                only_b <= 1'b0;
                if (ours && got && h_ackd) begin
                    acked     <= 1'b1;
                    acked_tog <= got_tog;
                    if (rid_ok && !x_tmr[14]) begin
                        have_rep <= 1'b1;
                        need     <= {1'b0, x_tmr} + {2'b0, x_tmr[14:1]};
                    end
                end
                if (ours && made && h_ackd) flip <= ~flip;
                if (pend) begin
                    pend <= 1'b0;
                    if (h_ackd && good) begin
                        ev[1]   <= ~ev[1];
                        btn_had <= btn_put;
                    end else begin
                        ev[2]   <= ~ev[2];
                    end
                    skip <= sent && !h_ackd;
                end
            end else if (h_kind == 2'd0) begin
                if (nb == 3'd0) b1 <= h_byte;
                if (nb == 3'd1) b2 <= h_byte;
                if (nb == 3'd1) su_clr <= su_dat && b1 == 8'h02 && h_byte == 8'h01;
                if (nb != 3'd7) nb <= nb + 3'd1;
                if (su_hit) begin
                    flip <= 1'b0;  acked <= 1'b0;  have_rep <= 1'b0;
                end
            end else if (h_kind == 2'd2 && is_in && nb == 3'd2 &&
                         {b2[2:0], b1} == {c_ep, c_addr}) begin
                ours  <= 1'b1;
                x_tmr <= 15'd0;
                if (flip) use_o <= 1'b1;                // the PID has to be swapped
                if (go_s && len_ok) begin
                    if (skip) begin
                        skip <= 1'b0;
                        // the mouse will resend; carry the button command on it
                        if ({c_bset, c_bclr} != 10'd0) begin
                            use_o  <= 1'b1;
                            only_b <= 1'b1;
                        end
                    end else begin
                        use_o <= 1'b1;
                        pend  <= 1'b1;
                        ev[0] <= ~ev[0];
                        may_make <= make_s && acked && have_rep && room && !made_frame;
                    end
                end
            end
        end
        if (cut) have_rep <= 1'b0;      // a STALL: nothing more is made until a real report
        if (up_r == 2'b10) use_o <= 1'b0;   // the device burst ended: the answer is over
    end

    // ---- device side: bits in.  Every answer of the mouse is looked at, for its
    // toggle; it is only sent again (run) when there is something to add.
    wire look = up && ours;
    wire run  = up && use_o;
    wire bit_stb, bit_val, bit_end;
    fsls_rx #(.FAST_MULT(1)) u_rx_d (
        .clk(clk), .rst(rst), .ls(ls), .on(look), .dat(d_dat_s), .se0(d_se0_s), .dir(1'b1),
        .ev_stb(), .ev_kind(), .ev_dir(), .ev_data(),
        .bit_stb(bit_stb), .bit_val(bit_val), .bit_end(bit_end)
    );

    // ---- the report made in place of a NAK.  Its bits go through the same changes as
    // the mouse's would.  DATA starts with a one; NAK and STALL with a zero.  The third
    // bit tells those two apart: for a STALL the packet is cut short, the host rejects
    // it, and the next poll's STALL is passed on.
    reg        making;
    reg [3:0]  dn;                      // the mouse's bits after the first
    reg [1:0]  gw;
    reg [15:0] gcrc;
    reg [7:0]  last_btn;
    wire       gen_stb, gen_val, gen_end;
    wire       src_stb = making ? gen_stb : bit_stb && !nak_start;
    wire       src_val = making ? gen_val : bit_val;
    wire       src_end = making ? gen_end : bit_end;

    // ---- change them
    reg        dpid;                    // the mouse's PID is DATA0 or DATA1
    reg        in_pid;                  // the first eight bits
    reg        is_data;
    reg        id_ok;
    reg [7:0]  sr;
    reg [2:0]  nbit;
    reg [6:0]  idx;                     // payload byte
    reg        bstart;                  // a payload byte starts with the next bit
    reg        stb_q;                   // a bit was taken in the clock before this one
    // 12-bit X and Y packed into three bytes: Y starts four bits into its first byte,
    // right after X's last bit, so it is loaded there and not at the start of a byte
    wire       y_mid = c_yw == 5'd12;
    reg [15:0] add_sh;                  // what is being added to the current field
    reg [4:0]  add_n;                   // bits of it left
    reg        zero;                    // the field's own value is blocked
    reg        carry;
    reg [4:0]  set_sh, clr_sh;
    reg [15:0] dcrc;

    wire in_body = is_data && id_ok && idx < c_len;
    wire in_crc  = is_data && (idx == c_len || idx == c_len + 7'd1);
    wire adding  = in_body && add_n != 5'd0;
    wire phys    = src_val & ~(adding & zero);
    wire sum     = phys ^ add_sh[0] ^ carry;
    // DATA0 and DATA1 differ in bits 3 and 7
    wire swap    = flip && dpid && !making && nbit[1:0] == 2'd3;
    wire out     = in_pid  ? src_val ^ swap :
                   in_crc  ? src_val ^ dcrc[0] :
                   adding  ? sum :
                   in_body ? (src_val & ~clr_sh[0]) | set_sh[0] : src_val;
    wire fb      = dcrc[0] ^ (in_body & (out ^ src_val));
    wire [7:0] sr_n = {src_val, sr[7:1]};
    wire pid_is_data = sr_n == PID_DATA0 || sr_n == PID_DATA1;    // C3, 4B: bit 7 differs

    function [4:0] low_n(input [4:0] n);        // ones for the first n of 5 buttons
        low_n = (n >= 5'd5) ? 5'h1F : ~(5'h1F << n[2:0]);
    endfunction

    always @(posedge clk) begin
        bstart <= 1'b0;
        stb_q  <= look && src_stb;
        if (!look) begin
            in_pid <= 1'b1;  is_data <= 1'b0;  id_ok <= 1'b1;  nbit <= 3'd0;  idx <= 7'd0;
            add_n <= 5'd0;  carry <= 1'b0;  set_sh <= 5'd0;  clr_sh <= 5'd0;  dcrc <= 16'd0;
        end else begin
            if (src_stb) begin
                sr   <= sr_n;
                nbit <= nbit + 3'd1;
                if (!in_pid) begin
                    if (in_body || in_crc)
                        dcrc <= (in_body && fb) ? ((dcrc >> 1) ^ 16'hA001) : (dcrc >> 1);
                    if (adding) begin
                        carry  <= (phys & add_sh[0]) | (carry & (phys ^ add_sh[0]));
                        add_sh <= add_sh >> 1;
                        add_n  <= add_n - 5'd1;
                    end
                    set_sh <= set_sh >> 1;
                    clr_sh <= clr_sh >> 1;
                end
                if (nbit == 3'd7) begin
                    bstart <= 1'b1;
                    if (in_pid) begin
                        in_pid  <= 1'b0;
                        // a resend of a report the host has had is left alone
                        is_data <= making ||
                                   (pid_is_data && (pend || only_b) && !(acked && acked_tog == sr_n[7]));
                    end else begin
                        if (idx == 7'd0 && c_id != 8'd0 && sr_n != c_id) id_ok <= 1'b0;
                        if (idx != 7'd127) idx <= idx + 7'd1;
                    end
                end
            end
            if (bstart && in_body) begin
                if (c_xw != 5'd0 && !only_b && idx == {1'b0, c_xoff}) begin
                    add_sh <= c_tx;  add_n <= c_xw;  carry <= 1'b0;  zero <= c_lock[1:0] == 2'b11;
                end
            end
            if (in_body && c_yw != 5'd0 && !only_b && idx == {1'b0, c_yoff} &&
                (y_mid ? (stb_q && nbit == 3'd4) : bstart)) begin
                add_sh <= c_ty;  add_n <= c_yw;  carry <= 1'b0;  zero <= c_lock[3:2] == 2'b11;
            end
            if (bstart && in_body) begin
                if (c_ww != 5'd0 && !only_b && idx == {1'b0, c_woff}) begin
                    add_sh <= c_tw;  add_n <= c_ww;  carry <= 1'b0;  zero <= c_lock[5:4] == 2'b11;
                end
                if (c_pok && !only_b && idx == {1'b0, c_poff}) begin
                    add_sh <= {8'd0, c_tp};  add_n <= 5'd8;  carry <= 1'b0;  zero <= 1'b0;
                end
                if (c_bn != 5'd0 && idx == {1'b0, c_boff}) begin
                    set_sh <= c_bset & low_n(c_bn);
                    clr_sh <= c_bclr & low_n(c_bn);
                    btn_put <= {c_bset, c_bclr};
                end
            end
        end
    end

    // sent: a data packet went to the host.  good: whole and as expected.
    always @(posedge clk) begin
        if (rst || (h_stb && h_kind == 2'd2)) begin
            good <= 1'b0;
            sent <= 1'b0;
            got  <= 1'b0;
            made <= 1'b0;
        end else begin
            if (look && !making && bit_stb && in_pid && nbit == 3'd7) begin
                got     <= pid_is_data;
                got_tog <= sr_n[7];
            end
            if (nak_start) made <= 1'b1;
            if (run && src_end) begin
                good <= is_data && id_ok && !cut && nbit == 3'd0 && idx == c_len + 7'd2;
                sent <= is_data;
            end
        end
    end

    // the mouse's last real report ID and button byte
    wire dbyte = look && !making && got && bit_stb && !in_pid && nbit == 3'd7;
    always @(posedge clk) begin
        if (dbyte && idx == 7'd0) rid_ok <= c_id == 8'd0 || sr_n == c_id;
        if (dbyte && c_bn != 5'd0 && idx == {1'b0, c_boff} && (c_id == 8'd0 || rid_ok))
            last_btn <= sr_n;
    end

    wire [4:0] level;                   // bits waiting in the queue
    assign nak_start = run && may_make && !making && bit_stb && in_pid && nbit == 3'd0 &&
                       !bit_val;
    wire       g_tog  = ~(acked_tog ^ flip);
    wire [7:0] g_byte = in_pid ? {g_tog, 1'b1, 2'b00, ~g_tog, 3'b011} :
                        (idx == 7'd0 && c_id != 8'd0) ? c_id :
                        (c_bn != 5'd0 && idx == {1'b0, c_boff}) ? last_btn : 8'd0;
    assign gen_val = in_crc ? ~gcrc[0] : g_byte[nbit];
    assign gen_end = cut || (!in_pid && idx == c_len + 7'd2);
    assign gen_stb = making && !gen_end && gw == 2'd0 && level[4:3] == 2'd0;

    always @(posedge clk) begin
        if (look && bit_stb && in_pid && nbit == 3'd0 && !making) dpid <= bit_val;
        if (!look) begin
            making <= 1'b0;  cut <= 1'b0;  dn <= 4'd0;  gw <= 2'd0;  gcrc <= 16'hFFFF;
        end else begin
            if (nak_start) making <= 1'b1;
            if (making) begin
                gw <= gw + 2'd1;
                if (bit_stb && !dn[3]) begin
                    dn <= dn + 4'd1;
                    // a NAK and a STALL both start with a zero; the bits that follow
                    // tell a real packet from a handshake, and a STALL from a NAK
                    if (dn != 4'd7 && bit_val != NAK_REST[dn[2:0]]) cut <= 1'b1;
                end
                if (gen_stb && !in_pid)
                    gcrc <= (in_body && (gcrc[0] ^ gen_val)) ? ((gcrc >> 1) ^ 16'hA001)
                                                             : (gcrc >> 1);
            end
        end
    end

    // ---- bits out: a 32-bit queue, then SYNC / NRZI / stuffing / EOP
    localparam [2:0] E_WAIT = 3'd0, E_SYNC = 3'd1, E_BITS = 3'd2, E_SE0 = 3'd3, E_J = 3'd4;

    wire [7:0] per = ls ? P_LS[7:0] : P_FS[7:0];

    // bit times since the host's token, stops at 15
    reg [7:0] t_tmr;
    reg [3:0] t_bits;
    always @(posedge clk) begin
        if (!use_o) begin
            t_tmr <= 8'd0;  t_bits <= 4'd0;
        end else if (t_tmr == per - 8'd1) begin
            t_tmr <= 8'd0;
            if (t_bits != 4'd15) t_bits <= t_bits + 4'd1;
        end else begin
            t_tmr <= t_tmr + 8'd1;
        end
    end

    reg       q [0:31];
    reg [4:0] wp, rp;
    reg       ended;
    reg [2:0] es;
    reg [7:0] tmr;
    reg       tick;
    reg [2:0] n;
    reg [2:0] ones;

    wire stuff = ones == 3'd6;
    wire empty = wp == rp;
    wire pop   = tick && es == E_BITS && !stuff && !empty;
    assign level = wp - rp;

    always @(posedge clk) begin
        if (run && src_stb) q[wp] <= out;
    end

    always @(posedge clk) begin
        tick <= run && tmr == per - 8'd2;
        if (!run) begin
            wp <= 5'd0;  rp <= 5'd0;  ended <= 1'b0;
            es <= E_WAIT;  tmr <= 8'd0;  n <= 3'd0;  ones <= 3'd0;
            o_dat <= ~ls;  o_se0 <= 1'b0;
        end else begin
            tmr <= tick ? 8'd0 : tmr + 8'd1;
            if (src_stb) wp <= wp + 5'd1;
            if (pop)     rp <= rp + 5'd1;
            if (src_end) ended <= 1'b1;

            if (tick) begin
                case (es)
                    E_WAIT: begin
                        if (n != 3'd7) n <= n + 3'd1;
                        if (n == LAG - 1 || (n != 3'd0 && t_bits >= T_TURN)) begin
                            es    <= E_SYNC;
                            n     <= 3'd1;
                            o_dat <= ~o_dat;            // first of SYNC's seven zeros
                        end
                    end
                    E_SYNC: begin
                        n <= n + 3'd1;
                        if (n == 3'd7) begin            // the closing one: level held
                            es   <= E_BITS;
                            ones <= 3'd1;
                        end else begin
                            o_dat <= ~o_dat;
                        end
                    end
                    E_BITS: begin
                        if (stuff) begin
                            o_dat <= ~o_dat;
                            ones  <= 3'd0;
                        end else if (!empty) begin
                            if (q[rp]) begin
                                ones <= ones + 3'd1;
                            end else begin
                                o_dat <= ~o_dat;
                                ones  <= 3'd0;
                            end
                        end else if (ended) begin
                            es    <= E_SE0;
                            o_se0 <= 1'b1;
                            n     <= 3'd0;
                        end
                    end
                    E_SE0: begin
                        n <= n + 3'd1;
                        if (n == 3'd1) begin
                            es    <= E_J;
                            o_se0 <= 1'b0;
                            o_dat <= ~ls;
                        end
                    end
                    default: ;                          // J until the repeater lets go
                endcase
            end
        end
    end
endmodule

`default_nettype wire
