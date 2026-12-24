// hid_hold.v  -  hold one HID report: the host gets each report one poll later
//
// STATUS: high speed, and full/low-speed devices behind a high-speed hub (split
// transactions).  Simulated (sim/test_hid_hold.py); the high-speed path has run on a
// board (docs/HARDWARE-BRINGUP.md), the hub path has not.
//
// Every interrupt-IN endpoint of a mouse or a keyboard in usb_parser's endpoint table is
// held.  An endpoint of any other kind (a controller, a receiver's status channel) is
// not: nothing is ever added to it, so its packets pass straight through, unchanged and
// with the device's own timing.  For a held endpoint the relay keeps the device's
// report and hands it to the host on the next poll.  Because the whole report is here
// before it is sent, it can be changed freely (hid_hs_rewrite, behind this module) and
// goes out with its own CRC.
//
// One poll of a held endpoint:
//
//   host    IN token                 passed to the device unchanged, always
//   device  DATA0/DATA1, good, new   stored; the relay sends the device its ACK
//           the same report again    ACKed again, dropped (the device missed our ACK)
//           damaged, or no room      no ACK: the device sends it again
//           NAK, STALL, NYET         passed to the host as they are, unless the relay
//                                    has a report to hand over (below)
//   relay   to the host, in place of the device's packet:
//             a report is waiting    DATA: the oldest one
//             none, but input is to  DATA: made from the last report sent.  Mouse: its
//             be added               report ID and buttons, everything else 0.  Others:
//                                    a copy.  (hid_hs_rewrite then adds to it)  Only in
//                                    place of a NAK, never in front of a report of the
//                                    device's own, and for the mouse only at a time its
//                                    own reports would come (the rhythm, below)
//             neither                the device's handshake; NAK if the device sent a
//                                    report (it is now waiting here)
//   host    ACK                      not passed to the device.  The report is done:
//                                    it becomes "the last report sent"
//           anything else            the same report is offered again on the next poll
//
// When the relay answers.  A report it has ready starts in the clock after the device's
// packet starts, so the host sees the timing the device has.  A NAK for a report that
// is being stored goes out when the device's packet has ended.
//
// Long reports.  The host waits 736 to 816 bit times for an answer, and a NAK that
// starts when a 64-byte report has ended is at that limit: on a board about one such
// report in ten was answered too late.  The host had given up and sent its next packet,
// and the device, left without its ACK, sent the report again.  A NAK sent before the
// end lets the host go on while the device is still sending.  Its next packet, to
// another endpoint of the same device, then runs into the report (seen on a board as
// damaged reports).  So the NAK goes out early, when 33 bytes of the report have come,
// only where the host has nothing else to ask the device: when the endpoint is the only
// one in the table.  That is the case that needs it, a mouse whose one endpoint also
// carries long reports for its own software.  Otherwise it waits for the end.
//
// The queue holds two reports per endpoint.  It normally holds one; the second place is
// used when the host did not ACK and the device has already sent the next one.
//
// Behind a high-speed hub (split transactions) the hub has already ACKed the device and
// the host sends no ACK:
//   - a report in two pieces (MDATA, then DATA0/1 in a later complete-split) is put
//     together here; the host is answered NYET for the first piece
//   - the relay answers when the hub's packet has ended, and not at all if that packet
//     was damaged: the host then asks again and the hub sends it again
//   - a report handed to the host counts as taken at the host's next start-split to
//     that endpoint.  If the host asks again first (another complete-split) it gets the
//     same report again, whatever the hub answers that time
//
// Memory: one block RAM, 8 endpoints x 4 pages x 64 bytes.  Of an endpoint's four pages
// at most three are in use (the two queue places and the last report sent), so there
// is always one to receive into.  Payload only is stored; the CRC16 is checked on the
// way in and made again on the way out.  An endpoint that sends a packet of more than
// 64 bytes is not held from then on.  A second block RAM holds the last 2048 gaps
// between the mouse's own reports, which give the times for reports made here (the
// mouse's rhythm, below).
//
// Data toggles.  The relay is the receiver for the device and the sender for the host,
// so it keeps both: the device's last accepted DATA0/DATA1 and the host's next one.
// SET_CONFIGURATION, SET_INTERFACE and CLEAR_FEATURE(endpoint) put both back to DATA0
// for the endpoints they name and empty their queue.
//
// 60 MHz ULPI clock domain.

`default_nettype none

module hid_hold (
    input  wire         clk,
    input  wire         rst,
    input  wire         en,             // high-speed relay running

    input  wire         h_sop,          // host side PHY, its pins in the current cycle
    input  wire         h_valid,
    input  wire [7:0]   h_data,
    input  wire         d_sop,          // device side PHY
    input  wire         d_valid,
    input  wire [7:0]   d_data,
    input  wire         d_eop,
    input  wire         d_err,

    input  wire [191:0] ep_table,       // usb_parser
    input  wire [3:0]   sel_m,          // {chosen, entry}: which mouse, which keyboard
    input  wire [3:0]   sel_k,

    // report layout and what is waiting to be added (hid_map, hid_add_state)
    input  wire [7:0]   m_id,
    input  wire [7:0]   k_id,
    input  wire [5:0]   m_btn_off,
    input  wire [4:0]   m_btn_n,
    input  wire [5:0]   m_x_off,        // where X and Y start, to tell a fast report
    input  wire [5:0]   m_y_off,
    input  wire         m_p12,          // X and Y are the packed 12-bit pair
    input  wire         add_moving,     // movement or wheel is waiting
    input  wire         add_empty,      // a report with no movement in it is asked for
    input  wire         m_want,         // anything is to be changed in a mouse report
    input  wire         k_want,         //   ... in a keyboard report
    input  wire [4:0]   btn_set,
    input  wire [4:0]   btn_clr,
    input  wire [47:0]  key_add,
    input  wire [31:0]  key_blk,

    // hid_map's layouts follow the chosen entries a few clocks late.  A new layout is
    // not taken while a report of ours may be on its way (lay_hold), and nothing is
    // changed or made for an entry until its layout has arrived.
    input  wire         lay_pend,       // hid_map: a new layout is arriving or waiting
    output wire         lay_hold,

    // device -> host stream as hid_hs_rewrite and hs_channel are to see it
    output reg          s_sop,
    output reg          s_valid,
    output reg  [7:0]   s_data,
    output reg          s_eop,
    output reg          s_err,
    output reg          go,             // with s_sop: hid_hs_rewrite is to change this packet
    output reg  [1:0]   go_kind,        //   1 keyboard, 2 mouse
    output reg  [5:0]   go_len,         //   its payload length
    // buttons and keys as that packet is to carry them: taken when the packet starts,
    // so that what the host is known to have is exactly what was sent
    output reg  [4:0]   ov_btn_set,
    output reg  [4:0]   ov_btn_clr,
    output reg  [47:0]  ov_key_add,
    output reg  [31:0]  ov_key_blk,
    // host -> device stream as hs_channel is to see it
    output wire         h_sop_o,
    output wire [7:0]   h_data_o,

    // hid_add_state: m_start latches a take, then exactly one of the others follows
    output reg          m_start,
    output reg          m_ack,
    output reg          m_lost,
    output reg          m_hold,

    // for the report stream (app_stream.v), in step with s_*
    output wire         ev_start,       // a report to the host begins
    output wire         ev_byte,        //   a byte of it (CRC included)
    output reg          ev_commit,      // strobe: the host took the report on ev_slot
    output reg          ev_mod,         //   it was changed or made here
    output reg          ev_made,        //   made here
    output reg          ev_add,         //   it carried the take
    output reg  [2:0]   ev_slot,

    output reg  [2:0]   m_slot,         // endpoint-table entry of the chosen mouse
    output reg  [2:0]   k_slot,         //   and keyboard
    output wire         m_have_o,
    output reg  [15:0]  n_changed,      // reports changed or made, and taken by the host
    output reg  [7:0]   n_lost          // reports changed or made, and not taken
);
    localparam [7:0] PID_IN = 8'h69, PID_SETUP = 8'h2D, PID_SPLIT = 8'h78,
                     PID_DATA0 = 8'hC3, PID_DATA1 = 8'h4B, PID_MDATA = 8'h0F,
                     PID_ACK = 8'hD2, PID_NAK = 8'h5A, PID_STALL = 8'h1E, PID_NYET = 8'h96,
                     PID_SOF = 8'hA5;
    localparam [1:0] K_KBD = 2'd1, K_MOUSE = 2'd2;
    localparam [1:0] EM_NONE = 2'd0, EM_HEAD = 2'd1, EM_MADE = 2'd2, EM_HSK = 2'd3;

    function [15:0] crc16_byte(input [15:0] c, input [7:0] d);
        integer n;
        reg [15:0] x;
        begin
            x = c ^ {8'h00, d};
            for (n = 0; n < 8; n = n + 1)
                x = x[0] ? ((x >> 1) ^ 16'hA001) : (x >> 1);
            crc16_byte = x;
        end
    endfunction

    // -------------------------------------------------------------- which endpoints
    // The chosen mouse and keyboard: the first configured entry of that kind, or the
    // entry named by sel_m / sel_k.
    reg        m_have, k_have;
    reg        n_m_have, n_k_have;
    reg [2:0]  n_m_slot, n_k_slot;
    integer    i;
    wire [23:0] e_m = ep_table[24*sel_m[2:0] +: 24];
    wire [23:0] e_k = ep_table[24*sel_k[2:0] +: 24];
    always @(*) begin : pick
        n_m_have = 1'b0;  n_k_have = 1'b0;
        n_m_slot = 3'd0;  n_k_slot = 3'd0;
        for (i = 7; i >= 0; i = i - 1)
            if (ep_table[24*i + 23] && ep_table[24*i + 22]) begin
                if (ep_table[24*i + 20 +: 2] == K_MOUSE) begin n_m_have = 1'b1;  n_m_slot = i; end
                if (ep_table[24*i + 20 +: 2] == K_KBD)   begin n_k_have = 1'b1;  n_k_slot = i; end
            end
        if (sel_m[3]) begin
            n_m_have = e_m[23] && e_m[22] && e_m[21:20] == K_MOUSE;
            n_m_slot = sel_m[2:0];
        end
        if (sel_k[3]) begin
            n_k_have = e_k[23] && e_k[22] && e_k[21:20] == K_KBD;
            n_k_slot = sel_k[2:0];
        end
    end
    assign m_have_o = m_have;

    // -------------------------------------------------------------- page memory
    reg  [7:0]  mem [0:2047];           // {entry, page, byte}
    reg  [10:0] raddr, waddr;
    reg  [7:0]  rq, wdata;
    reg         we;
    always @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rq <= mem[raddr];
    end
    reg  [6:0]  plen   [0:31];          // payload length of {entry, page}
    reg  [7:0]  pfirst [0:31];          //   and its first byte (the report ID, if any)
    // The armed entry's two candidate reports (head of the queue, and the last one sent
    // that a made report copies), read a clock ahead so the report decision does not wait
    // on this memory.  The device cannot answer a poll in the clock after its IN token
    // (bus turn-around), and an entry's pages do not change between arming it and its
    // answer, so these are in step by the time the decision is made.
    reg  [6:0]  pre_hlen, pre_llen;     // length of the head page / the last-sent page
    reg  [7:0]  pre_hfst, pre_lfst;     //   and their first byte

    localparam [6:0] HOLD_MAX = 7'd64;  // the longest report that is held (a page of the memory)
    localparam [6:0] LONG_AT  = 7'd33;  // bytes of a report after which its NAK no longer waits

    // -------------------------------------------------------------- per-entry state
    reg  [7:0]  slot_ok;                // a configured endpoint of a mouse or a keyboard
    reg  [7:0]  ep_any;                 // a configured endpoint of any kind
    reg         lone;                   // the table has one endpoint: the host asks the device nothing else
    reg  [7:0]  big;                    // sent a report of more than HOLD_MAX bytes: not held
    reg  [1:0]  cnt     [0:7];          // reports waiting, 0..2
    reg  [1:0]  pg_head [0:7];          //   the oldest
    reg  [1:0]  pg_sec  [0:7];          //   the one after it
    reg  [1:0]  pg_last [0:7];          // the last report sent that one can be made from
    reg  [7:0]  last_v;
    reg  [7:0]  d_tog_v, d_tog;         // the device's last accepted DATA1
    reg  [7:0]  h_tog;                  // the host's next PID is DATA1
    reg  [7:0]  redo_made;              // a made report went out and was not ACKed: the
                                        //   host may have it, so it goes again first
    reg  [7:0]  hd_sent;                // a queued (device) report went out and was not yet
                                        //   taken: its retransmits must match the first send,
                                        //   so new input is not folded into them -- the host
                                        //   may already hold the first copy (DATA toggle)
    reg  [7:0]  md_v;                   // split: first piece of a report is here
    reg  [6:0]  md_n    [0:7];          //   that many bytes
    reg  [1:0]  sp_sent [0:7];          // split: handed over, waits for the next start-split
    reg  [7:0]  sp_go, sp_can;          //   (EM_HEAD = the oldest report, EM_MADE = a made one)

    // -------------------------------------------------------------- host token
    reg  [7:0]  tk_pid, tk_b1;
    reg  [1:0]  tk_n;
    reg         sp_sc, sp_tok, sp_tsc;
    wire        tk_now = h_valid && tk_n == 2'd1 && tk_pid == PID_IN;
    reg  [10:0] tq;
    reg         tq_v, tq_ss, tq_cs;
    reg         arm_v, arm_cs;          // the next device packet answers an IN to arm_slot
    reg  [2:0]  arm_slot;

    // requests that put an endpoint's toggle back to DATA0
    reg  [1:0]  su;
    reg  [2:0]  su_n;
    reg  [6:0]  su_addr;
    reg  [7:0]  su_b0, su_b1;
    wire        su_at   = h_valid && su == 2'd2 && su_n == 3'd4;
    wire        su_clrf = su_b0 == 8'h02 && su_b1 == 8'h01;
    wire        su_cfg  = su_b0 == 8'h00 && su_b1 == 8'h09;
    wire        su_ifc  = su_b0 == 8'h01 && su_b1 == 8'h0B;
    reg  [7:0]  su_mask;
    integer     sm;
    always @(*) begin
        su_mask = 8'd0;
        for (sm = 0; sm < 8; sm = sm + 1)
            if (su_at && ep_table[24*sm + 13 +: 7] == su_addr)
                su_mask[sm] = su_cfg ||
                              (su_ifc && ep_table[24*sm +: 8] == h_data) ||
                              (su_clrf && h_data[7] && ep_table[24*sm + 9 +: 4] == h_data[3:0]);
    end

    // -------------------------------------------------------------- overlay not yet at the host
    reg  [9:0]  btn_snap;               // buttons / keys in the last report the host took
    reg  [79:0] key_snap;
    wire        dirty_m = {btn_set, btn_clr} != btn_snap;
    // The keyboard's 80 bits are compared a clock ahead: the answer to the device's packet
    // is decided from this register, not from the comparison.  Both sides change far from
    // the start of a device packet (keys on a command from the other PC, the snapshot when
    // the host takes a report, which is a whole IN token before the device can answer).
    reg         dirty_k;
    // "Movement is waiting" comes from the totals in hid_add_state through a long compare.
    // It is taken a clock later here for the same reason: it changes on a command, or when
    // a report of ours starts, and the next packet of the device is far from both.
    reg         add_mv;
    reg         take_out;               // m_start given, nothing after it yet
    reg         take_kept;              // the take went out and was not ACKed (m_hold)
    reg         sp_take;                // split: a held take waits for the next start-split
    reg  [2:0]  m_slot_q, k_slot_q;
    reg  [2:0]  m_set, k_set;           // not 0: that entry's layout is still on its way

    // -------------------------------------------------------------- the mouse's rhythm
    // A report made here in place of a NAK has to come when the mouse itself could have
    // sent one.  Mice differ: one answers every 8th poll exactly, another every 2nd, a
    // wireless one about every 8th but a poll or two early or late in a pattern of its
    // own.  So nothing is assumed.  The gaps between the mouse's own reports, counted in
    // microframes, are written to a ring of 2048 as they happen (a block RAM), and the
    // times for made reports are those same gaps played back in the order they came.
    // Nothing is left out or smoothed: a report that came late and the early one after
    // it, a stretch of reports 3 and 5 polls apart in turn, come back as often as the
    // mouse had them and in the same order.  A ring of 2048 is two seconds of a mouse at
    // 1000 reports a second, so what the mouse does once in some hundreds of reports is
    // in it about as often as the mouse does it.  After 2048 new gaps nothing is left of
    // an earlier rhythm.
    //
    // Which gaps count.  A mouse moving slowly leaves out reports it has no count for,
    // and those gaps say nothing about when it can report.  A gap is kept when the report
    // that ends it and the one before it both moved 4 counts or more on an axis (the hand
    // is moving fast enough for every report to have something in it), or when it and the
    // gap before it are 1 or 2 microframes (nothing shorter is being left out; one short
    // gap alone is a report that came late).  A gap of 127 or more is a pause,
    // and so is one that two or more of the gaps being played back fit into (a hand that
    // stops dead and starts again).
    //
    // Another rate.  2048 gaps of the old rate must not stay in play when the mouse is set
    // to another one.  A fast gap turned away as a pause does not fit what is being played
    // back (set slower), and neither does a gap that is kept but is half the gap being
    // played back or less (set faster).  After 15 such in a row what was known is dropped
    // and learned anew.  A spacing of about the same size (8 becoming 6 and 10 in turn)
    // takes the place of the old one as the ring turns.
    //
    // Playing back.  g_cnt counts microframes since the last mark: a report of the mouse's
    // own taken by the host, or the end of the gap being played.  When the gap has run, the
    // next one is fetched and a place for a made report opens until the mouse is next
    // polled.  The first two places after a report of the mouse's own stay shut: while the
    // mouse is reporting, what is to be added goes into its reports, and nothing is made
    // between them.
    //
    // Until 8 gaps are known a report is made at any poll, as there is nothing to go by.
    (* ram_style = "block", no_rw_check *)
    reg  [6:0]  gmem [0:2047];
    reg  [6:0]  g_m, g_q;               // the gap being played (gmem[g_rd], two clocks later)
    reg  [10:0] g_wr, g_rd;
    reg  [3:0]  g_n;                    // gaps known, 0..8
    reg         g_full;                 // the ring has gone round
    reg  [6:0]  r_cnt;                  // microframes since the mouse's last own report (127: long ago)
    reg  [6:0]  g_cnt;                  //   ... since the last mark
    reg  [1:0]  g_skip;                 // places passed since the mouse's last own report, up to 2
    reg         r_pd;                   // that report was a fast one
    reg  [3:0]  g_rej;                  // gaps in a row that do not fit what is being played back
    reg         r_short;                // the gap before this one was 1 or 2 microframes
    wire        g_short = r_cnt <= 7'd2 && r_short;
    reg         on_beat;                // a place for a made report is open
    wire        g_known = g_n[3];
    wire [10:0] g_rd1   = (!g_full && g_rd + 11'd1 == g_wr) ? 11'd0 : g_rd + 11'd1;
    wire        sof_now = h_sop && h_data == PID_SOF;

    // -------------------------------------------------------------- the armed entry
    wire [1:0]  a_cnt   = cnt[arm_slot];
    wire [1:0]  a_sent  = sp_sent[arm_slot];
    wire        a_is_m  = m_have && arm_slot == m_slot;
    wire        a_is_k  = k_have && arm_slot == k_slot && !a_is_m;
    wire        a_make  = last_v[arm_slot] &&
                          ((a_is_m && m_set == 3'd0 && (add_mv || dirty_m)) ||
                           (a_is_k && k_set == 3'd0 && dirty_k));
    // An empty report on request: only in place of the mouse's NAK, and not behind a hub.
    // It is left out of early_now, so it never goes in front of a report of the mouse's
    // own; that report uses the request up instead.
    wire        a_empty = last_v[arm_slot] && a_is_m && m_set == 3'd0 && add_empty && !arm_cs;
    // In place of a NAK the mouse's report is made only on the mouse's own beat (below).
    wire        a_beat  = !a_is_m || on_beat;
    wire        hold_now  = en && arm_v && slot_ok[arm_slot] && !big[arm_slot];
    wire        d_is_data = d_data == PID_DATA0 || d_data == PID_DATA1;
    wire        d_is_md   = d_data == PID_MDATA && arm_cs;
    wire        d_is_hsk  = d_data == PID_NAK || d_data == PID_STALL || d_data == PID_NYET;
    wire        a_again   = arm_cs && a_sent != 2'd0;
    // what is owed to the host whatever the device says now
    wire [1:0]  owed_now  = a_again             ? a_sent  :
                            redo_made[arm_slot] ? EM_MADE :
                            a_cnt != 2'd0       ? EM_HEAD : EM_NONE;
    // in place of the device's handshake
    wire [1:0]  rep_now   = !d_is_hsk                     ? EM_NONE :
                            d_data == PID_NYET            ? (a_again ? a_sent : EM_NONE) :
                            owed_now != EM_NONE           ? owed_now :
                            (d_data == PID_NAK && a_beat && (a_make || a_empty)) ? EM_MADE :
                                                                                  EM_NONE;
    // In place of the device's report, as it starts (not behind a hub): only what is owed.
    // Nothing is made here.  A made report in front of the mouse's own would be a report
    // the mouse cannot send: one poll before its own, off its beat.  What is waiting to be
    // added goes into the mouse's report instead, when that is handed over.
    wire [1:0]  early_now = (!d_is_data || arm_cs)        ? EM_NONE : owed_now;
    wire        supp_now  = hold_now && (d_is_data || d_is_md || rep_now != EM_NONE);
    // a page of that entry that is not in use
    reg  [1:0]  free_pg;
    reg  [3:0]  used;
    always @(*) begin
        used = 4'd0;
        if (last_v[arm_slot])  used[pg_last[arm_slot]] = 1'b1;
        if (a_cnt != 2'd0)     used[pg_head[arm_slot]] = 1'b1;
        if (a_cnt == 2'd2)     used[pg_sec[arm_slot]]  = 1'b1;
        free_pg = !used[0] ? 2'd0 : !used[1] ? 2'd1 : !used[2] ? 2'd2 : 2'd3;
    end

    // -------------------------------------------------------------- the device's packet
    reg         supp;                   // the device packet going by is not passed on
    reg         capturing, eop_q;
    reg  [2:0]  c_slot;
    reg         c_cs, c_md, c_tog, c_err, c_start0, c_early;
    reg         c_pre, c_nakd;          // a long report may be NAKed before its end; it was
    reg  [1:0]  c_cnt, c_wpg, c_sent;
    reg  [6:0]  c_n;
    reg  [15:0] c_crc;
    reg  [7:0]  c_first;
    wire [6:0]  c_len = c_n - 7'd2;
    wire        c_ok  = !c_err && c_n >= 7'd2 && c_n <= HOLD_MAX + 7'd2 && c_crc == 16'hB001;
    wire        c_new = !d_tog_v[c_slot] || d_tog[c_slot] != c_tog;

    // -------------------------------------------------------------- our packet to the host
    localparam [2:0] E_IDLE = 3'd0, E_PID = 3'd1, E_BYTE = 3'd2, E_C0 = 3'd3, E_C1 = 3'd4,
                     E_EOP = 3'd5, E_HPID = 3'd6, E_HEOP = 3'd7;
    reg  [2:0]  e_st;
    reg  [2:0]  e_slot;
    reg         e_cs, e_made, e_go, e_can, e_dense;
    reg  [1:0]  e_kind;
    reg  [7:0]  e_pid;
    reg  [6:0]  e_len, e_i;
    reg  [15:0] e_crc;
    reg         s_rpt;                  // s_* carries a report of ours
    // a made mouse report keeps the report ID and the buttons; movement, wheel and
    // whatever else the mouse reports are 0
    wire [5:0]  e_ix   = e_i[5:0];
    wire        e_keep = (e_ix == 6'd0 && m_id != 8'd0) ||
                         (m_btn_n != 5'd0 && (e_ix == m_btn_off ||
                                              (m_btn_n > 5'd8 && e_ix == m_btn_off + 6'd1)));
    wire [7:0]  e_byte = (e_made && e_kind == K_MOUSE && !e_keep) ? 8'd0 : rq;

    assign ev_start = s_sop && s_rpt;
    assign ev_byte  = s_valid && s_rpt;

    // the host's ACK for a report of ours, and our ACK to the device
    reg         await_ack;
    reg  [2:0]  wa_slot;
    reg         wa_made, wa_go, wa_can, wa_dense;
    reg  [1:0]  wa_kind;
    reg         ack_go;
    assign h_sop_o  = (h_sop && !(en && await_ack && h_data == PID_ACK)) || ack_go;
    assign h_data_o = ack_go ? PID_ACK : h_data;

    // the report on cf_slot was taken by the host: settled one clock later, in one place
    reg         cf_v, cf_made, cf_go, cf_can, cf_take, cf_dense;
    reg         sp_dense;               // split: the mouse's report that was handed over was a fast one
    // a byte of 4 counts or more either way (as the low byte of X or Y)
    wire        rq_big  = !(rq[7:2] == 6'd0 || (rq[7:2] == 6'h3F && rq[1:0] != 2'd0));
    wire        rq_fast = (e_ix == m_x_off && rq_big) ||
                          (!m_p12 && e_ix == m_y_off && rq_big) ||
                          (m_p12 && e_ix == m_y_off + 6'd1 && rq != 8'h00 && rq != 8'hFF);
    reg  [2:0]  cf_slot;
    // a movement report of the mouse's own was taken (cf_can: its own report ID).  The same
    // endpoint may carry other reports, for the mouse's own software; one of those says
    // nothing about the hand, and must not shut the places after it.
    wire        g_own = cf_v && !cf_made && cf_can && m_have && cf_slot == m_slot;
    // ... and the gap that ends with it is kept
    wire        g_put = !rst && en && g_own && r_cnt != 7'd127 && r_cnt != 7'd0 &&
                        ((cf_dense && r_pd && !(g_known && g_skip == 2'd2)) || g_short);
    // ... or it does not fit what is being played back: kept, but half the gap being played
    // or less (a faster rate), or a fast one turned away as a pause (a slower rate)
    wire        g_odd = g_put ? g_known && {r_cnt, 1'b0} <= {1'b0, g_q} :
                                r_cnt != 7'd127 && cf_dense && r_pd;

    // The ring of gaps: one write port, one read port, nothing else, so that it is a block
    // RAM.  The gap is read two clocks ahead of its use; it is used once a microframe.  A
    // read of the place being written may give the old gap or the new one: both are gaps
    // of the mouse, and the read is done again in the next clock.
    always @(posedge clk) begin
        if (g_put) gmem[g_wr] <= r_cnt;
        g_m <= gmem[g_rd];
        g_q <= g_m;
    end
    reg  [1:0]  cf_kind;

    // -------------------------------------------------------------- blocking helpers
    reg         do_em;
    reg  [1:0]  em_what;
    reg  [7:0]  em_hpid;
    reg  [2:0]  em_sl;
    reg         em_cs;
    reg  [1:0]  em_pg;
    reg  [1:0]  em_kind;
    reg         em_can, em_g;
    reg  [6:0]  em_len;
    reg  [7:0]  em_fst;
    reg         pop_c;
    reg  [1:0]  lc;
    integer     e;

    // a report of ours may be decided on or on its way through hid_hs_rewrite: from the
    // IN token to a held endpoint until the end of our packet
    assign lay_hold = arm_v || capturing || eop_q || e_st != E_IDLE || s_rpt;

    always @(posedge clk) begin
        m_start   <= 1'b0;
        m_ack     <= 1'b0;
        m_lost    <= 1'b0;
        m_hold    <= 1'b0;
        ev_commit <= 1'b0;
        ev_add    <= 1'b0;
        ack_go    <= 1'b0;
        tq_v      <= 1'b0;
        we        <= 1'b0;
        eop_q     <= 1'b0;
        cf_v      <= 1'b0;
        go        <= 1'b0;
        s_rpt     <= 1'b0;
        do_em     = 1'b0;
        em_what   = EM_NONE;
        em_hpid   = PID_NAK;
        em_sl     = 3'd0;
        em_cs     = 1'b0;
        pop_c     = 1'b0;
        lc        = 2'd0;

        m_have   <= n_m_have;
        k_have   <= n_k_have;
        m_slot   <= n_m_slot;
        k_slot   <= n_k_slot;
        m_slot_q <= m_slot;
        k_slot_q <= k_slot;
        // Another entry was chosen, or a new layout came for the chosen one.  hid_map's
        // layout follows m_slot / k_slot a few clocks later (usb_sniffer's store, then
        // hid_map), and later still while a report is on its way (lay_hold).  Nothing is
        // changed or made for that kind until it is there.
        if (rst || !en)                         m_set <= 3'd0;
        else if (m_slot != m_slot_q)            m_set <= 3'd5;
        else if (lay_pend)                      begin if (m_set == 3'd0) m_set <= 3'd1; end
        else if (m_set > 3'd1)                  m_set <= m_set - 3'd1;
        else if (m_set == 3'd1 && !lay_hold)    m_set <= 3'd0;
        if (rst || !en)                         k_set <= 3'd0;
        else if (k_slot != k_slot_q)            k_set <= 3'd5;
        else if (lay_pend)                      begin if (k_set == 3'd0) k_set <= 3'd1; end
        else if (k_set > 3'd1)                  k_set <= k_set - 3'd1;
        else if (k_set == 3'd1 && !lay_hold)    k_set <= 3'd0;
        for (e = 0; e < 8; e = e + 1) begin
            ep_any[e]  <= ep_table[24*e + 23] && ep_table[24*e + 22];
            slot_ok[e] <= ep_table[24*e + 23] && ep_table[24*e + 22] &&
                          (ep_table[24*e + 20 +: 2] == K_MOUSE || ep_table[24*e + 20 +: 2] == K_KBD);
        end
        lone <= ep_any != 8'd0 && (ep_any & (ep_any - 8'd1)) == 8'd0;

        // the armed entry's head and last-sent reports, read a clock ahead (see the decl):
        // the report decision then reads these registers, not the page memory.
        pre_hlen <= plen  [{arm_slot, pg_head[arm_slot]}];
        pre_hfst <= pfirst[{arm_slot, pg_head[arm_slot]}];
        pre_llen <= plen  [{arm_slot, pg_last[arm_slot]}];
        pre_lfst <= pfirst[{arm_slot, pg_last[arm_slot]}];

        // the device's stream, one clock later, unless the packet is held back
        s_sop   <= d_sop   && !supp_now;
        s_valid <= d_valid && !supp;
        s_eop   <= d_eop   && !supp;
        s_err   <= d_err   && !supp;
        s_data  <= d_data;

        dirty_k <= {key_add, key_blk} != key_snap;
        add_mv  <= add_moving;

        if (rst || !en) begin
            // The rhythm is the mouse's, not the bus's: it is kept over a suspend and
            // forgotten with the mouse (below).  Only the counting starts again.
            r_cnt <= 7'd127;  g_cnt <= 7'd0;  g_skip <= 2'd0;  r_pd <= 1'b0;  r_short <= 1'b0;
            on_beat <= !g_known;
            if (rst) begin
                g_wr <= 11'd0;  g_rd <= 11'd0;  g_n <= 4'd0;  g_full <= 1'b0;
                g_rej <= 4'd0;
            end
            tk_n <= 2'd3;  tk_pid <= 8'd0;  sp_tok <= 1'b0;  sp_sc <= 1'b0;  sp_tsc <= 1'b0;
            arm_v <= 1'b0;  su <= 2'd0;
            supp <= 1'b0;  capturing <= 1'b0;
            e_st <= E_IDLE;  await_ack <= 1'b0;
            sp_go <= 8'd0;  sp_can <= 8'd0;
            btn_snap <= 10'd0;  key_snap <= 80'd0;
            sp_take <= 1'b0;  take_kept <= 1'b0;
            if (take_out) m_lost <= 1'b1;
            take_out <= 1'b0;
            s_sop <= 1'b0;  s_valid <= 1'b0;  s_eop <= 1'b0;  s_err <= 1'b0;
            // Data toggles, stored reports and their counts are persistent endpoint
            // state.  USB keeps them across a suspend (en low) and clears them only on a
            // bus reset or a re-configuration -- the latter handled per-endpoint by the
            // slot_ok / su_mask path in the else branch, and a bus reset re-enumerates
            // (slot_ok drops, su_mask fires) so it clears them there too.  Clear here on
            // rst only: clearing on a mere en-low loses the queued report and flips the
            // toggle on resume, and the host then rejects the resumed report forever.
            if (rst) begin
                big <= 8'd0;  last_v <= 8'd0;  d_tog_v <= 8'd0;  h_tog <= 8'd0;  md_v <= 8'd0;
                redo_made <= 8'd0;  hd_sent <= 8'd0;
                for (e = 0; e < 8; e = e + 1) begin
                    cnt[e] <= 2'd0;  sp_sent[e] <= 2'd0;
                end
                n_changed <= 16'd0;  n_lost <= 8'd0;
            end
        end else begin
            // ------------------------------------------------ the host took a report
            // (first, so that a report stored in this same clock goes on top of it)
            // ------------------------------------------------ the mouse's rhythm
            if (d_sop && hold_now && a_is_m && g_known) on_beat <= 1'b0;    // polled: the place is gone
            if (!g_known) on_beat <= 1'b1;
            if (sof_now) begin
                if (r_cnt != 7'd127) r_cnt <= r_cnt + 7'd1;
                if (g_known && g_cnt + 7'd1 >= g_q) begin
                    g_cnt <= 7'd0;
                    g_rd  <= g_rd1;
                    if (g_skip == 2'd2) on_beat <= 1'b1;
                    else                g_skip  <= g_skip + 2'd1;
                end else if (g_cnt != 7'd127) begin
                    g_cnt <= g_cnt + 7'd1;
                end
            end
            // only a movement report of the mouse counts (g_own, above)
            if (g_own) begin
                r_cnt  <= 7'd0;
                g_cnt  <= 7'd0;
                g_skip <= 2'd0;
                r_pd   <= cf_dense;
                if (g_known) begin
                    on_beat <= 1'b0;
                    g_rd    <= g_rd1;
                end
                r_short <= r_cnt != 7'd0 && r_cnt <= 7'd2;
                if (g_put) begin                    // (the write itself is with the memory)
                    g_wr       <= g_wr + 11'd1;
                    if (g_wr == 11'd2047) g_full <= 1'b1;
                    if (!g_known) g_n <= g_n + 4'd1;
                    g_rej      <= 4'd0;
                end
                // 15 running that do not fit: another rate.  Forget, and learn anew.
                if (g_odd) begin
                    g_rej <= g_rej + 4'd1;
                    if (g_rej == 4'd14) begin
                        g_wr <= 11'd0;  g_rd <= 11'd0;  g_n <= 4'd0;  g_full <= 1'b0;
                        g_rej <= 4'd0;
                    end
                end
            end
            // another mouse: its rhythm is not this one's
            if (m_slot != m_slot_q || !m_have) begin
                g_wr <= 11'd0;  g_rd <= 11'd0;  g_n <= 4'd0;  g_full <= 1'b0;
                r_cnt <= 7'd127;  r_pd <= 1'b0;  g_rej <= 4'd0;  r_short <= 1'b0;
            end

            if (cf_v) begin
                h_tog[cf_slot]   <= !h_tog[cf_slot];
                hd_sent[cf_slot] <= 1'b0;       // this report is taken; the next is fresh
                if (cf_made) begin
                    redo_made[cf_slot] <= 1'b0;
                end else if (cnt[cf_slot] != 2'd0) begin
                    if (cf_can) begin
                        pg_last[cf_slot] <= pg_head[cf_slot];
                        last_v[cf_slot]  <= 1'b1;
                    end
                    pg_head[cf_slot] <= pg_sec[cf_slot];
                    cnt[cf_slot]     <= cnt[cf_slot] - 2'd1;
                end
                ev_commit <= 1'b1;
                ev_slot   <= cf_slot;
                ev_mod    <= cf_go || cf_made;
                ev_made   <= cf_made;
                ev_add    <= cf_take;
                if (cf_take) begin
                    m_ack     <= 1'b1;
                    take_kept <= 1'b0;
                end
                if ((cf_go || cf_made) && n_changed != 16'hFFFF) n_changed <= n_changed + 16'd1;
                if (cf_can && cf_kind == K_MOUSE) btn_snap <= {ov_btn_set, ov_btn_clr};
                if (cf_can && cf_kind == K_KBD)   key_snap <= {ov_key_add, ov_key_blk};
            end
            // a held take whose endpoint is no longer the chosen one: it went out, count it
            if (sp_take && (m_slot != m_slot_q || !m_have)) begin
                m_ack     <= 1'b1;
                take_kept <= 1'b0;
                sp_take   <= 1'b0;
            end

            // ------------------------------------------------ device side
            if (d_sop) begin
                supp      <= supp_now;
                capturing <= 1'b0;
                arm_v     <= 1'b0;
                if (hold_now && (d_is_data || d_is_md)) begin
                    capturing <= 1'b1;
                    c_slot    <= arm_slot;
                    c_cs      <= arm_cs;
                    c_md      <= d_is_md;
                    c_tog     <= d_data[3];
                    c_err     <= 1'b0;
                    c_crc     <= 16'hFFFF;
                    c_cnt     <= a_cnt;
                    c_wpg     <= free_pg;
                    c_sent    <= a_again ? a_sent : 2'd0;
                    c_early   <= early_now != EM_NONE;
                    c_pre     <= lone && !arm_cs && early_now == EM_NONE;
                    c_nakd    <= 1'b0;
                    c_start0  <= !(arm_cs && md_v[arm_slot]);
                    c_n       <= (arm_cs && md_v[arm_slot]) ? md_n[arm_slot] : 7'd0;
                    if (early_now != EM_NONE) begin
                        do_em   = 1'b1;
                        em_what = early_now;
                        em_sl   = arm_slot;
                    end
                end else if (hold_now && rep_now != EM_NONE) begin
                    do_em   = 1'b1;
                    em_what = rep_now;
                    em_sl   = arm_slot;
                    em_cs   = arm_cs;
                end
            end
            if (capturing) begin
                if (d_valid) begin
                    if (c_n < 7'd64) begin
                        we    <= 1'b1;
                        waddr <= {c_slot, c_wpg, c_n[5:0]};
                        wdata <= d_data;
                    end
                    if (c_n == 7'd0) c_first <= d_data;
                    c_crc <= crc16_byte(c_crc, d_data);
                    if (c_n != 7'd127) c_n <= c_n + 7'd1;
                end
                if (d_err) c_err <= 1'b1;
                if (d_eop) begin
                    capturing <= 1'b0;
                    eop_q     <= 1'b1;
                end
                // the NAK for a long report, before its end (see the top of the file)
                if (c_pre && !c_nakd && c_n >= LONG_AT) begin
                    c_nakd  <= 1'b1;
                    do_em   = 1'b1;
                    em_what = EM_HSK;
                    em_hpid = PID_NAK;
                    em_sl   = c_slot;
                    em_cs   = 1'b0;
                end
            end
            // the device's packet has ended: keep it or not, and answer whoever waits
            if (eop_q) begin
                // the queue as it is now, a report taken in this very clock counted out
                pop_c = cf_v && !cf_made && cf_slot == c_slot && cnt[c_slot] != 2'd0;
                lc    = cnt[c_slot] - {1'b0, pop_c};
                if (c_n > HOLD_MAX + 7'd2) big[c_slot] <= 1'b1;
                if (c_md) begin
                    md_v[c_slot] <= c_ok;
                    md_n[c_slot] <= c_len;
                    if (c_ok && c_start0) pfirst[{c_slot, c_wpg}] <= c_first;
                    if (c_ok) begin
                        do_em   = 1'b1;
                        em_what = (c_sent != 2'd0) ? c_sent : EM_HSK;
                        em_hpid = PID_NYET;
                    end
                end else begin
                    md_v[c_slot] <= 1'b0;
                    if (c_ok && c_new && lc != 2'd2) begin
                        plen[{c_slot, c_wpg}] <= c_len;
                        if (c_start0) pfirst[{c_slot, c_wpg}] <= c_first;
                        if (lc == 2'd0) pg_head[c_slot] <= c_wpg;
                        else            pg_sec[c_slot]  <= c_wpg;
                        cnt[c_slot]     <= lc + 2'd1;
                        d_tog_v[c_slot] <= 1'b1;
                        d_tog[c_slot]   <= c_tog;
                        ack_go          <= !c_cs;
                    end else if (c_ok && !c_new) begin
                        ack_go <= !c_cs;
                    end
                    if (!c_early && !c_nakd && !(c_cs && !c_ok)) begin
                        do_em   = 1'b1;
                        em_what = !c_cs          ? EM_HSK :
                                  c_sent != 2'd0 ? c_sent :
                                  c_cnt != 2'd0  ? EM_HEAD : EM_HSK;
                        em_hpid = PID_NAK;
                    end
                end
                em_sl = c_slot;
                em_cs = c_cs;
            end

            // ------------------------------------------------ start our packet to the host
            // The report's length and first byte come from the registers read a clock
            // ahead (pre_*), not the page memory, so this decision is off that read's path.
            // em_sl is always the armed entry (the IN path, or the capture that followed
            // it), whose head and last-sent pages have not changed since it was armed, so
            // the registers hold exactly plen/pfirst of {em_sl, em_pg}.
            em_pg   = (em_what == EM_MADE) ? pg_last[em_sl] : pg_head[em_sl];
            em_len  = (em_what == EM_MADE) ? pre_llen : pre_hlen;
            em_fst  = (em_what == EM_MADE) ? pre_lfst : pre_hfst;
            em_kind = (m_have && em_sl == m_slot) ? K_MOUSE :
                      (k_have && em_sl == k_slot) ? K_KBD : 2'd0;
            // a report of the chosen mouse or keyboard that can be changed: its own
            // report ID, and a length that hid_hs_rewrite can count
            em_can  = em_len != 7'd0 && em_len < 7'd64 &&
                      (em_kind == K_MOUSE ? (m_set == 3'd0 &&
                                             (m_id == 8'd0 || em_fst == m_id)) :
                       em_kind == K_KBD   ? (k_set == 3'd0 &&
                                             (k_id == 8'd0 || em_fst == k_id)) : 1'b0);
            // A queued report that was already sent and is being re-sent (hd_sent) must
            // match its first copy, which the host may already hold.  So a retransmit
            // carries only a take that is being kept (take_kept, from that same first
            // copy); newly arrived movement or a button change is not folded in -- it
            // waits for the next fresh report.
            em_g    = em_can && (em_what == EM_MADE ||
                                 (em_kind == K_MOUSE ?
                                    (hd_sent[em_sl] ? take_kept : (m_want || dirty_m || take_kept)) :
                                    k_want));
            if (do_em) begin
                e_slot <= em_sl;
                e_cs   <= em_cs;
                if (em_what == EM_HSK) begin
                    e_st  <= E_HPID;
                    e_pid <= em_hpid;
                end else begin
                    e_st   <= E_PID;
                    e_pid  <= h_tog[em_sl] ? PID_DATA1 : PID_DATA0;
                    raddr  <= {em_sl, em_pg, 6'd0};
                    e_len  <= em_len;
                    e_i    <= 7'd0;
                    e_crc  <= 16'hFFFF;
                    e_made <= em_what == EM_MADE;
                    e_dense <= 1'b0;
                    e_kind <= em_kind;
                    e_can  <= em_can;
                    e_go   <= em_g;
                    if (em_g && em_kind == K_MOUSE) begin
                        m_start  <= 1'b1;
                        take_out <= 1'b1;
                    end
                    // Only a report that carries the overlay records it as sent.  A queued
                    // report going out again unchanged (em_g low) must not: a button or
                    // key changed since its first copy would count as shown to the host,
                    // and no report would be made for it.
                    if (em_g && em_kind == K_MOUSE) {ov_btn_set, ov_btn_clr} <= {btn_set, btn_clr};
                    if (em_g && em_kind == K_KBD)   {ov_key_add, ov_key_blk} <= {key_add, key_blk};
                end
            end

            case (e_st)
                E_PID: begin
                    s_sop   <= 1'b1;
                    s_data  <= e_pid;
                    s_rpt   <= 1'b1;
                    go      <= e_go;
                    go_kind <= e_kind;
                    go_len  <= e_len[5:0];
                    ev_slot <= e_slot;
                    raddr   <= raddr + 11'd1;
                    e_st    <= (e_len == 7'd0) ? E_C0 : E_BYTE;
                end
                E_BYTE: begin
                    s_valid <= 1'b1;
                    s_data  <= e_byte;
                    s_rpt   <= 1'b1;
                    e_crc   <= crc16_byte(e_crc, e_byte);
                    if (!e_made && e_kind == K_MOUSE && e_can && rq_fast) e_dense <= 1'b1;
                    raddr   <= raddr + 11'd1;
                    e_i     <= e_i + 7'd1;
                    if (e_i + 7'd1 == e_len) e_st <= E_C0;
                end
                E_C0: begin
                    s_valid <= 1'b1;
                    s_data  <= ~e_crc[7:0];
                    s_rpt   <= 1'b1;
                    e_st    <= E_C1;
                end
                E_C1: begin
                    s_valid <= 1'b1;
                    s_data  <= ~e_crc[15:8];
                    s_rpt   <= 1'b1;
                    e_st    <= E_EOP;
                end
                E_EOP: begin
                    s_eop <= 1'b1;
                    e_st  <= E_IDLE;
                    if (e_cs) begin
                        // split: no ACK will come.  It counts at the next start-split.
                        sp_sent[e_slot] <= e_made ? EM_MADE : EM_HEAD;
                        if (m_have && e_slot == m_slot) sp_dense <= e_dense;
                        sp_go[e_slot]   <= e_go;
                        sp_can[e_slot]  <= e_can;
                        if (take_out) begin
                            take_out  <= 1'b0;
                            m_hold    <= 1'b1;
                            take_kept <= 1'b1;
                            sp_take   <= 1'b1;
                        end
                    end else begin
                        await_ack <= 1'b1;
                        wa_slot   <= e_slot;
                        wa_made   <= e_made;
                        wa_dense  <= e_dense;
                        wa_go     <= e_go;
                        wa_can    <= e_can;
                        wa_kind   <= e_kind;
                        // a queued (device) report is now out and awaiting its ACK: freeze
                        // its content so a retransmit (ACK lost) matches this first copy
                        if (!e_made) hd_sent[e_slot] <= 1'b1;
                    end
                end
                E_HPID: begin
                    s_sop  <= 1'b1;
                    s_data <= e_pid;
                    e_st   <= E_HEOP;
                end
                E_HEOP: begin
                    s_eop <= 1'b1;
                    e_st  <= E_IDLE;
                end
                default: ;
            endcase

            // ------------------------------------------------ host side
            if (h_sop) begin
                tk_pid <= h_data;
                tk_n   <= 2'd0;
                arm_v  <= 1'b0;
                sp_tok <= tk_pid == PID_SPLIT;
                sp_tsc <= sp_sc;
                su     <= (h_data == PID_SETUP)                  ? 2'd1 :
                          (su == 2'd1 && h_data == PID_DATA0)    ? 2'd2 : 2'd0;
                su_n   <= 3'd0;
                if (await_ack) begin
                    await_ack <= 1'b0;
                    if (h_data == PID_ACK) begin
                        cf_v     <= 1'b1;
                        cf_slot  <= wa_slot;
                        cf_made  <= wa_made;
                        cf_dense <= wa_dense;
                        cf_go    <= wa_go;
                        cf_can   <= wa_can;
                        cf_kind  <= wa_kind;
                        cf_take  <= take_out;
                        take_out <= 1'b0;
                    end else begin
                        if (wa_made) redo_made[wa_slot] <= 1'b1;
                        if (wa_go && n_lost != 8'hFF) n_lost <= n_lost + 8'd1;
                        if (take_out) begin
                            take_out  <= 1'b0;
                            m_hold    <= 1'b1;
                            take_kept <= 1'b1;
                        end
                    end
                end
            end else if (h_valid) begin
                if (tk_n == 2'd0) begin
                    tk_b1 <= h_data;
                    sp_sc <= h_data[7];
                    if (su == 2'd1) su_addr <= h_data[6:0];
                end
                if (tk_n != 2'd3) tk_n <= tk_n + 2'd1;
                if (tk_now) begin
                    tq    <= {tk_b1[6:0], h_data[2:0], tk_b1[7]};
                    tq_v  <= 1'b1;
                    tq_ss <= sp_tok && !sp_tsc;
                    tq_cs <= sp_tok && sp_tsc;
                end
                if (su == 2'd2) begin
                    if (su_n == 3'd0) su_b0 <= h_data;
                    if (su_n == 3'd1) su_b1 <= h_data;
                    if (su_n != 3'd7) su_n <= su_n + 3'd1;
                end
            end
            // which entry that IN token was for, a clock after it
            if (tq_v)
                for (e = 0; e < 8; e = e + 1)
                    if (slot_ok[e] && ep_table[24*e + 9 +: 11] == tq) begin
                        if (tq_ss) begin
                            // start-split: the host has moved on from the last report
                            md_v[e] <= 1'b0;
                            if (sp_sent[e] != 2'd0) begin
                                cf_v    <= 1'b1;
                                cf_slot <= e;
                                cf_made <= sp_sent[e] == EM_MADE;
                                cf_dense <= sp_dense;
                                cf_go   <= sp_go[e];
                                cf_can  <= sp_can[e];
                                cf_kind <= (m_have && m_slot == e) ? K_MOUSE :
                                           (k_have && k_slot == e) ? K_KBD : 2'd0;
                                cf_take <= sp_take && m_have && m_slot == e;
                                if (m_have && m_slot == e) sp_take <= 1'b0;
                            end
                            sp_sent[e] <= 2'd0;
                        end else begin
                            arm_v    <= 1'b1;
                            arm_slot <= e;
                            arm_cs   <= tq_cs;
                        end
                    end

            // ------------------------------------------------ an endpoint starts again
            for (e = 0; e < 8; e = e + 1)
                if (!slot_ok[e] || su_mask[e]) begin
                    cnt[e]       <= 2'd0;
                    last_v[e]    <= 1'b0;
                    d_tog_v[e]   <= 1'b0;
                    h_tog[e]     <= 1'b0;
                    redo_made[e] <= 1'b0;
                    hd_sent[e]   <= 1'b0;
                    md_v[e]      <= 1'b0;
                    sp_sent[e]   <= 2'd0;
                    big[e]       <= 1'b0;
                end
        end
    end
endmodule

`default_nettype wire
