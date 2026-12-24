// hid_add_input.v  -  changing mouse and keyboard reports as they pass
//
// STATUS: high speed, and full/low-speed devices behind a high-speed hub (split
// transactions).  A full/low-speed mouse plugged straight in is changed by fsls_add.v,
// beside the repeater; this file keeps what is waiting to be added for it too.
// Simulated (sim/test_hid_rewrite.py for the rewrite alone, sim/test_add_hs.py,
// sim/test_add_kbd.py, sim/test_add_split.py and sim/test_add_fsls.py through the whole
// relay).  The high-speed path has run on a board (docs/HARDWARE-BRINGUP.md); the hub
// and full/low-speed paths have not.
// Plan: docs/ADDING-INPUT-DESIGN.md.
//
// Where it sits (clk60 domain):
//
//   commands (a_cmd) ---------------------------> hid_add_state --take values, keys-->
//                                                      ^   |
//   host PHY bytes  --IN token, ACK--> hid_hold -------+   |   start / ack / lost
//   device PHY bytes ------------------^    | stored report v
//                                           +----> hid_hs_rewrite --> hs_channel --> host
//
//   hid_map         where each field sits in a report.  Boot-protocol layout until
//                   hid_desc_fields (hid_desc.v, inside usb_sniffer) has read the mouse's
//                   or keyboard's HID report descriptor, then the layout found there.
//                   usb_sniffer keeps one layout per interface and hands over those of
//                   the two endpoints input is being added to, so the layout changes
//                   when another mouse or keyboard is chosen (never in mid-report).
//                   A keyboard report can have a modifier byte, a key array (one usage
//                   per byte), a key bitmap (one bit per usage, "NKRO"), or several.
//   hid_add_state   what is waiting to be added: motion accumulators, added and
//                   blocked buttons, added and blocked keys.  Hands out a "take" for
//                   the next report (clamped to the field width) and only removes it
//                   from the accumulators when the host ACKs that report.
//   hid_hold        (hid_hold.v) keeps each report of the device and hands it to the
//                   host one poll later, so the whole report is here before it is
//                   sent.  An idle device answers NAK, so there is no report to change:
//                   then it sends a report of its own in place of the NAK, on the
//                   rhythm the mouse's own reports have had.  Keeps the DATA0/DATA1
//                   sequence right on both sides.
//   hid_hs_rewrite  changes the bytes of a report hid_hold sends (add to X/Y/wheel,
//                   set/clear buttons, insert/remove keys) and corrects the CRC16 that
//                   follows them to match.
//   hid_add_input   the wrapper that ties them together.
//
// Not covered here, still to do:
//   - full / low speed straight in: keyboards, and a report made for an idle mouse
//     (see fsls_add.v).
//   - fields that are not whole bytes, other than 12-bit X and Y packed into three
//     bytes; a horizontal scroll field wider than 8 bits; media keys.
//   - a report that a hub hands over in pieces (MDATA) is passed as it is.

`default_nettype none

// -------------------------------------------------------------------------------------
// Report layout.  Byte offsets inside the report payload (after the PID, before CRC).
// A width of 0 means "field not present".
// -------------------------------------------------------------------------------------
module hid_map (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear,           // device gone: back to boot layout

    // From hid_desc_fields: the mouse layout read from the HID report descriptor (usage
    // page 1: X 0x30, Y 0x31, wheel 0x38; page 9 buttons).  A field it could not place
    // comes with width 0.  Until desc_valid the boot layout below is used.
    // Horizontal scroll (page 0x0C AC Pan 0x238) comes beside it: an 8-bit field.
    input  wire        desc_valid,
    input  wire [7:0]  desc_m_id,       // report ID, 0 = reports have no ID byte
    input  wire [5:0]  desc_m_btn_off,
    input  wire [4:0]  desc_m_btn_n,    // buttons, one bit each from bit 0 of that byte
    input  wire [5:0]  desc_m_x_off,
    input  wire [4:0]  desc_m_x_w,      // 8, 16, or 12 for the packed pair
    input  wire [5:0]  desc_m_y_off,
    input  wire [4:0]  desc_m_y_w,
    input  wire [5:0]  desc_m_wh_off,
    input  wire [4:0]  desc_m_wh_w,
    input  wire        desc_m_pan_ok,
    input  wire [5:0]  desc_m_pan_off,

    output reg  [7:0]  m_id,
    output reg  [5:0]  m_btn_off,
    output reg  [4:0]  m_btn_n,         // 0 = no button field that can be changed
    output reg  [5:0]  m_x_off,
    output reg  [4:0]  m_x_w,
    output reg  [5:0]  m_y_off,
    output reg  [4:0]  m_y_w,
    output reg  [5:0]  m_wh_off,
    output reg  [4:0]  m_wh_w,
    output reg         m_pan_ok,        // the report has a horizontal scroll byte
    output reg  [5:0]  m_pan_off,

    // keyboard.  Boot layout (modifiers byte 0, keys bytes 2..7) until desc_k_valid.
    input  wire        desc_k_valid,
    input  wire [7:0]  desc_k_id,
    input  wire        desc_k_mod_ok,
    input  wire [5:0]  desc_k_mod_off,
    input  wire [5:0]  desc_k_keys_off,
    input  wire [3:0]  desc_k_n_keys,
    input  wire [5:0]  desc_k_bm_off,
    input  wire [7:0]  desc_k_bm_first,
    input  wire [7:0]  desc_k_bm_n,

    output reg  [7:0]  k_id,            // report ID, 0 = none
    output reg         k_mod_ok,        // modifier byte present (usages 0xE0..0xE7, bit 0..7)
    output reg  [5:0]  k_mod_off,
    output reg  [5:0]  k_keys_off,      // key array: one usage per byte
    output reg  [3:0]  k_n_keys,        //   bytes in it, 0 = none
    output reg  [5:0]  k_bm_off,        // key bitmap ("NKRO"): one bit per usage
    output reg  [7:0]  k_bm_first,      //   usage of bit 0 of its first byte
    output reg  [7:0]  k_bm_n,          //   bits in it, 0 = none

    // The layouts above are those of the endpoint-table entries input is being added
    // to, and they change when another entry is chosen.  desc_known / desc_k_known low
    // with the strobe: that entry's descriptor had no such report, use the boot layout.
    // A new layout is not taken while a report is on its way through the rewrite
    // (hold): half a report changed by one layout and half by another would still get
    // a good CRC.
    input  wire        desc_known,
    input  wire        desc_k_known,
    input  wire        hold,
    output wire        lay_pend        // a new layout is waiting for hold to end
);
    reg pend_m, pend_k;
    assign lay_pend = pend_m || pend_k || desc_valid || desc_k_valid;

    always @(posedge clk) begin
        if (desc_k_valid) pend_k <= 1'b1;
        if (rst || clear || ((pend_k || desc_k_valid) && !hold && !desc_k_known)) begin
            k_id <= 8'd0;
            k_mod_ok <= 1'b1;  k_mod_off <= 6'd0;
            k_keys_off <= 6'd2;  k_n_keys <= 4'd6;
            k_bm_off <= 6'd0;  k_bm_first <= 8'd0;  k_bm_n <= 8'd0;
        end else if ((pend_k || desc_k_valid) && !hold) begin
            k_id <= desc_k_id;
            k_mod_ok <= desc_k_mod_ok;  k_mod_off <= desc_k_mod_off;
            k_keys_off <= desc_k_keys_off;  k_n_keys <= desc_k_n_keys;
            k_bm_off <= desc_k_bm_off;  k_bm_first <= desc_k_bm_first;  k_bm_n <= desc_k_bm_n;
        end
        if (rst || clear || !hold) pend_k <= 1'b0;
    end

    always @(posedge clk) begin
        if (desc_valid) pend_m <= 1'b1;
        if (rst || clear || ((pend_m || desc_valid) && !hold && !desc_known)) begin
            m_id      <= 8'd0;          // boot mouse: buttons, X, Y, wheel, 8 bits each
            m_btn_off <= 6'd0;  m_btn_n <= 5'd5;
            m_x_off   <= 6'd1;  m_x_w  <= 5'd8;
            m_y_off   <= 6'd2;  m_y_w  <= 5'd8;
            m_wh_off  <= 6'd3;  m_wh_w <= 5'd8;
            m_pan_ok  <= 1'b0;  m_pan_off <= 6'd0;
        end else if ((pend_m || desc_valid) && !hold) begin
            m_id      <= desc_m_id;
            m_btn_off <= desc_m_btn_off;  m_btn_n <= desc_m_btn_n;
            m_x_off   <= desc_m_x_off;   m_x_w  <= desc_m_x_w;
            m_y_off   <= desc_m_y_off;   m_y_w  <= desc_m_y_w;
            m_wh_off  <= desc_m_wh_off;  m_wh_w <= desc_m_wh_w;
            m_pan_ok  <= desc_m_pan_ok;  m_pan_off <= desc_m_pan_off;
        end
        if (rst || clear || !hold) pend_m <= 1'b0;
    end
endmodule

// -------------------------------------------------------------------------------------
// Adding-input state.  Accumulates commands from km_cmd and hands out per-report values.
// -------------------------------------------------------------------------------------
module hid_add_state (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear,

    // from km_cmd
    input  wire        mv_valid,
    output wire        mv_ready,
    input  wire [1:0]  mv_kind,         // 0 x/y, 1 wheel, 2 pan, 3 discard pending
    input  wire        mv_now,          // x/y: a whole move from a command, not a renderer count
    input  wire [15:0] mv_x,
    input  wire [15:0] mv_y,
    input  wire [4:0]  btn_force_on,
    input  wire [4:0]  btn_force_off,
    input  wire [4:0]  btn_lock,
    input  wire [5:0]  axis_lock,       // mw- mw+ my- my+ mx- mx+
    input  wire        key_valid,
    output wire        key_ready,
    input  wire [1:0]  key_class,       // TODO: class 2 (media / consumer page) not handled
    input  wire [15:0] key_usage,
    input  wire [2:0]  key_action,

    // field widths, for clamping the take
    input  wire [4:0]  m_x_w,
    input  wire [4:0]  m_y_w,
    input  wire [4:0]  m_wh_w,
    input  wire        m_pan_ok,
    input  wire [13:0] step_cut,        // most counts per report and axis: 16383 less this

    // report cycle, from hid_track: m_start latches a take for the mouse report that is
    // about to pass; exactly one of these follows:
    //   m_ack    the host took that report
    //   m_lost   the report never came (NAK), so the take was not used
    //   m_hold   the take went out but no ACK was seen.  The host may or may not have
    //            taken it, and the device will send the same report again.  The take is
    //            kept as it is and goes into that report too: whichever copy the host
    //            keeps, it carries the take exactly once.
    input  wire        m_start,
    input  wire        m_ack,
    input  wire        m_lost,
    input  wire        m_hold,

    output reg  [15:0] take_x,          // signed, already clamped to the field width
    output reg  [15:0] take_y,
    output reg  [15:0] take_wh,
    output reg  [7:0]  take_pan,        // horizontal scroll
    output wire        add_moving,      // to km_cmd: movement is still waiting to go out
    output wire        add_empty,       // a report with no movement in it is asked for
    output wire        m_want,          // to hid_track: there is something to put in a mouse report
    output wire        k_want,          //   ... in a keyboard report

    // buttons, applied as  out = (phys & ~btn_clr) | btn_set
    output wire [4:0]  btn_set,
    output wire [4:0]  btn_clr,
    output wire [5:0]  axis_block,

    output wire        take_held_o,     // a take is kept for the device's repeat

    // keys: added presses (up to 6 usages) and blocked usages (up to 4)
    output reg  [47:0] key_add,         // 6 x 8-bit usage, 0 = empty slot
    output reg  [31:0] key_blk          // 4 x 8-bit usage, 0 = empty slot
);
    reg signed [31:0] acc_x, acc_y, acc_wh;
    reg signed [31:0] acc_pan;

    // ---- whole moves, one to a report
    // A move that comes whole from a command (mv_now) is meant as one report: the program
    // that sent it has shaped its movement move by move.  Two of them often arrive
    // within one report time of each other, sent a millisecond apart and carried in the
    // same USB frame.  Added into one report they would show as one step twice the size
    // and a report missing after it.  So up to four are kept in order and each report
    // takes one: the oldest, on top of whatever else is owed (counts from the renderer,
    // what a clamped take left over).  A fifth finds no room and is simply owed with the
    // rest, so nothing is ever lost.
    //
    // acc_x / acc_y stay the total of everything owed.  All that is kept beside them is
    // the sum of the queued moves behind the oldest (`rest`): a report is offered the
    // total less that.
    reg  signed [11:0] q_x [0:3];
    reg  signed [11:0] q_y [0:3];
    reg  [1:0]         q_rd, q_wr;
    reg  [2:0]         q_n;
    reg  signed [13:0] rest_x, rest_y;
    reg                took_head;       // the take on its way includes the oldest queued move
    wire [1:0]         q_rd1  = q_rd + 2'd1;
    wire signed [11:0] nh_x   = q_x[q_rd1];     // the move behind the oldest
    wire signed [11:0] nh_y   = q_y[q_rd1];
    wire signed [31:0] offer_x = acc_x - {{18{rest_x[13]}}, rest_x};
    wire signed [31:0] offer_y = acc_y - {{18{rest_y[13]}}, rest_y};
    reg               take_void;        // "discard pending" came while a take was on the wire
    reg               take_held;        // the take is kept for the next report (m_hold)
    // A move of (0, 0) asks for one report with no movement in it: a mouse sends those
    // when its sensor saw motion too small to make a count.  The next report the host
    // takes, made here or the mouse's own, uses the request up.
    reg               empty_req;
    assign add_empty  = empty_req;

    assign mv_ready   = 1'b1;
    assign key_ready  = 1'b1;
    assign btn_set    = btn_force_on;
    assign btn_clr    = btn_force_off | btn_lock;
    assign axis_block = axis_lock;
    assign m_want     = add_moving || empty_req || (btn_set != 5'd0) || (btn_clr != 5'd0) ||
                        (axis_block != 6'd0);
    assign take_held_o = take_held;
    assign k_want     = (key_add != 48'd0) || (key_blk != 32'd0);

    // Clamp an accumulator to what one report can carry.
    //   8-bit field   -127..127.  The rewrite adds with saturation, so the sum cannot wrap.
    //   16-bit field  -16383..16383.  Its low byte is on the wire before its high byte
    //                 is seen, so the sum cannot be clamped; half the range each for the
    //                 device and for the added part means it cannot wrap either, unless
    //                 the device itself reports more than 16384 counts in one report.
    //   12-bit field  -1023..1023, by the same reasoning (half of -2048..2047).  Only X
    //                 and Y, and only as the packed pair (see hid_hs_rewrite).
    // A setting can make the limit smaller (step_cut), never larger.
    reg [13:0] lim16;
    reg [9:0]  lim12;
    reg [6:0]  lim8;
    always @(posedge clk) begin
        // a limit of 0 would leave movement waiting for ever: it counts as 1
        lim16 <= (step_cut == 14'd16383) ? 14'd1 : 14'd16383 - step_cut;
        lim12 <= (lim16 > 14'd1023) ? 10'd1023 : lim16[9:0];
        lim8  <= (lim16 > 14'd127) ? 7'd127 : lim16[6:0];
    end
    function [15:0] clamp;
        input signed [31:0] v;
        input [4:0]         w;
        input [13:0]        l16;
        input [9:0]         l12;
        input [6:0]         l8;
        reg signed [31:0]   l;
        begin
            l = (w == 5'd8) ? {25'd0, l8} : (w == 5'd12) ? {22'd0, l12} : {18'd0, l16};
            if (w == 5'd8 || w == 5'd12 || w == 5'd16)
                clamp = (v > l) ? l[15:0] : (v < -l) ? -l[15:0] : v[15:0];
            else
                clamp = 16'd0;          // field absent or width not handled
        end
    endfunction
    // width 12 counts only for X and Y together; anywhere else it is "not handled"
    wire       p12   = m_x_w == 5'd12 && m_y_w == 5'd12;
    wire [4:0] cw_x  = (m_x_w  == 5'd12 && !p12) ? 5'd0 : m_x_w;
    wire [4:0] cw_y  = (m_y_w  == 5'd12 && !p12) ? 5'd0 : m_y_w;
    wire [4:0] cw_wh = (m_wh_w == 5'd12)         ? 5'd0 : m_wh_w;
    // Counts for a field this mouse does not have (or has in a form that is not handled)
    // can never go out, so they do not count as waiting: no report is made for them and
    // a script that waits for "nothing waiting" is not held up.  They are kept all the
    // same: while the report descriptor is being read, in several packets, the relay
    // knows X and Y for a moment before it knows the wheel.
    // Whole moves that are waiting count even when they add up to nothing: a step right
    // and a step left are two reports, not none.
    assign add_moving = (cw_x  != 5'd0 && acc_x  != 0) || (cw_y != 5'd0 && acc_y != 0) ||
                        (cw_wh != 5'd0 && acc_wh != 0) || (m_pan_ok && acc_pan != 0) ||
                        (q_n != 3'd0 && (cw_x != 5'd0 || cw_y != 5'd0));

    integer i;
    reg     placed;
    reg signed [31:0] nx, ny, nw;
    reg signed [31:0] np;
    wire    discard = mv_valid && mv_kind == 2'd3;
    wire    q_fits  = mv_x[15:11] == {5{mv_x[11]}} && mv_y[15:11] == {5{mv_y[11]}};
    wire    q_pop   = m_ack && !take_void && took_head;
    wire    q_push  = mv_valid && mv_kind == 2'd0 && mv_now && q_fits &&
                      (mv_x != 16'd0 || mv_y != 16'd0) && (q_n != 3'd4 || q_pop);
    // the queue after this clock: is there still a move behind the one leaving, and does
    // the one arriving go behind another
    wire    q_more  = q_n > 3'd1;
    wire    q_back  = q_push && (q_pop ? q_more : q_n != 3'd0);
    reg signed [13:0] nrx, nry;
    always @(*) begin
        nrx = rest_x;  nry = rest_y;
        if (q_pop && q_more) begin      // the move behind becomes the oldest
            nrx = nrx - {{2{nh_x[11]}}, nh_x};
            nry = nry - {{2{nh_y[11]}}, nh_y};
        end
        if (q_back) begin
            nrx = nrx + {{2{mv_x[11]}}, mv_x[11:0]};
            nry = nry + {{2{mv_y[11]}}, mv_y[11:0]};
        end
    end
    wire signed [31:0] l8s = {25'd0, lim8};

    // a move and an ACK in the same clock both count
    always @(*) begin
        nx = acc_x;  ny = acc_y;  nw = acc_wh;  np = acc_pan;
        if (m_ack && !take_void) begin
            nx = nx - $signed(take_x);
            ny = ny - $signed(take_y);
            nw = nw - $signed(take_wh);
            np = np - $signed(take_pan);
        end
        if (mv_valid) begin
            case (mv_kind)
                2'd0: begin nx = nx + $signed(mv_x);  ny = ny + $signed(mv_y); end
                2'd1: nw = nw + $signed(mv_x);
                2'd2: np = np + $signed(mv_x);
                2'd3: begin nx = 0;  ny = 0;  nw = 0;  np = 0; end
            endcase
        end
    end

    always @(posedge clk) begin
        if (rst || clear) begin
            acc_x <= 0;  acc_y <= 0;  acc_wh <= 0;  acc_pan <= 0;
            take_x <= 0; take_y <= 0; take_wh <= 0; take_pan <= 0;
            take_void <= 1'b0;
            take_held <= 1'b0;
            empty_req <= 1'b0;
            rest_x <= 14'sd0;  rest_y <= 14'sd0;
            q_rd <= 2'd0;  q_wr <= 2'd0;  q_n <= 3'd0;
            took_head <= 1'b0;
        end else begin
            acc_x <= nx;  acc_y <= ny;  acc_wh <= nw;  acc_pan <= np;
            if (discard) begin
                rest_x <= 14'sd0;  rest_y <= 14'sd0;
                q_rd <= 2'd0;  q_wr <= 2'd0;  q_n <= 3'd0;
                took_head <= 1'b0;
            end else begin
                rest_x <= nrx;  rest_y <= nry;
                if (q_push) begin
                    q_x[q_wr] <= mv_x[11:0];
                    q_y[q_wr] <= mv_y[11:0];
                    q_wr <= q_wr + 2'd1;
                end
                if (q_pop) q_rd <= q_rd + 2'd1;
                q_n <= q_n + {2'd0, q_push} - {2'd0, q_pop};
            end
            if (m_ack || discard) empty_req <= 1'b0;
            if (mv_valid && mv_kind == 2'd0 && mv_x == 16'd0 && mv_y == 16'd0) empty_req <= 1'b1;

            // report cycle
            // A discard in the clock of m_start or m_hold counts for the take that is
            // on its way: it goes out as latched and is not owed afterwards.
            if (m_start) begin
                if (!take_held) begin
                    take_x    <= clamp(offer_x, cw_x,  lim16, lim12, lim8);
                    take_y    <= clamp(offer_y, cw_y,  lim16, lim12, lim8);
                    if (!discard) took_head <= q_n != 3'd0;
                    take_wh   <= clamp(acc_wh, cw_wh, lim16, lim12, lim8);
                    take_pan  <= !m_pan_ok      ? 8'd0 :
                                 (acc_pan > l8s)  ? l8s[7:0] :
                                 (acc_pan < -l8s) ? -l8s[7:0] : acc_pan[7:0];
                    take_void <= discard;
                end else if (discard) begin
                    take_void <= 1'b1;
                end
            end else if (m_hold) begin
                take_held <= 1'b1;
                if (discard) take_void <= 1'b1;
            end else if (m_ack || (m_lost && !take_held)) begin
                took_head <= 1'b0;                          // lost: the queued move stays where it is
                take_x <= 0; take_y <= 0; take_wh <= 0;     // lost: stays in the accumulator
                take_pan <= 0;
                take_void <= 1'b0;
                take_held <= 1'b0;
            end else if (discard) begin
                take_void <= 1'b1;      // the take on the wire is not owed any more
            end

        end

        // keys (keyboard page only: a usage above 255 is ignored).  A modifier
        // (0xE0..0xE7) is kept in a slot like any other key; hid_hs_rewrite puts it in
        // the modifier byte.  Like the button levels they outlive the device: a key
        // that a command holds or blocks is still held or blocked after a bus reset
        // or a re-plug, until a command lets it go.
        // TODO: soft release vs forced release, km.string timing, media keys.
        if (rst) begin
            key_add <= 48'd0;
            key_blk <= 32'd0;
        end else begin
            if (key_valid && key_class == 2'd1 &&
                (key_usage[15:8] == 8'd0 || key_action >= 3'd5)) begin
                placed = 1'b0;
                case (key_action)
                    3'd1: begin
                              for (i = 0; i < 6; i = i + 1)       // already down: nothing to do
                                  if (key_add[8*i +: 8] == key_usage[7:0]) placed = 1'b1;
                              for (i = 0; i < 6; i = i + 1)
                                  if (!placed && key_add[8*i +: 8] == 8'd0) begin
                                      key_add[8*i +: 8] <= key_usage[7:0];
                                      placed = 1'b1;
                                  end
                          end
                    3'd0, 3'd2: for (i = 0; i < 6; i = i + 1)
                              if (key_add[8*i +: 8] == key_usage[7:0])
                                  key_add[8*i +: 8] <= 8'd0;
                    3'd3: begin
                              for (i = 0; i < 4; i = i + 1)
                                  if (key_blk[8*i +: 8] == key_usage[7:0]) placed = 1'b1;
                              for (i = 0; i < 4; i = i + 1)
                                  if (!placed && key_blk[8*i +: 8] == 8'd0) begin
                                      key_blk[8*i +: 8] <= key_usage[7:0];
                                      placed = 1'b1;
                                  end
                          end
                    3'd4: for (i = 0; i < 4; i = i + 1)
                              if (key_blk[8*i +: 8] == key_usage[7:0])
                                  key_blk[8*i +: 8] <= 8'd0;
                    3'd5: key_add <= 48'd0;
                    3'd6: key_blk <= 32'd0;
                    default: ;
                endcase
            end
        end
    end
endmodule

// -------------------------------------------------------------------------------------
// High-speed byte rewrite.  Sits on the device -> host byte stream between the device
// side PHY and hs_channel, and is combinational: o_data is s_data in the same clock,
// changed or not.  Nothing is held back, so the relay's timing is what it was.
//
// A report packet is  PID, payload..., CRC16 lo, CRC16 hi.  The payload length is known
// in advance (hid_track), so the two CRC bytes can be put right in place.
//
// The device's CRC is not thrown away and recomputed: that would turn a report that was
// damaged on the way from the device into a valid one.  CRC16 is linear, so the CRC of
// the changed payload is the device's CRC XOR the CRC (started from 0) of the
// difference between the changed and the original bytes.  Only that difference is
// tracked and XORed into the two CRC bytes as they pass.  A report that arrived damaged
// stays damaged, and a report that was not changed leaves exactly as it came.
//
// A changed report of an unexpected length must not reach the host looking valid:
//   longer   the difference CRC went into two payload bytes, which by itself would
//            leave the packet's CRC right.  So the next byte, which proves the packet
//            is longer, is inverted: the CRC is then certainly wrong.
//   shorter  the device's CRC bytes were taken for payload and the difference CRC never
//            went in.  The CRC is wrong unless the difference happens to have a CRC of
//            0 (1 in 65536 for a difference spread over more than two bytes).
// The host drops the packet, the device sends it again, and hid_track learns the
// length again before anything else is changed.
// -------------------------------------------------------------------------------------
module hid_hs_rewrite (
    input  wire        clk,
    input  wire        rst,

    // source (device side PHY, as hs_channel sees it)
    input  wire        s_sop,
    input  wire        s_valid,
    input  wire [7:0]  s_data,
    // from hid_track, valid at s_sop
    input  wire        go,              // change this packet if it is DATA0 / DATA1
    input  wire [1:0]  go_kind,         //   1 keyboard, 2 mouse
    input  wire [5:0]  go_len,          //   payload bytes

    // map
    input  wire [7:0]  m_id,
    input  wire [5:0]  m_btn_off,
    input  wire [4:0]  m_btn_n,
    input  wire [5:0]  m_x_off,
    input  wire [4:0]  m_x_w,
    input  wire [5:0]  m_y_off,
    input  wire [4:0]  m_y_w,
    input  wire [5:0]  m_wh_off,
    input  wire [4:0]  m_wh_w,
    input  wire        m_pan_ok,
    input  wire [5:0]  m_pan_off,
    input  wire [7:0]  k_id,
    input  wire        k_mod_ok,
    input  wire [5:0]  k_mod_off,
    input  wire [5:0]  k_keys_off,
    input  wire [3:0]  k_n_keys,
    input  wire [5:0]  k_bm_off,
    input  wire [7:0]  k_bm_first,
    input  wire [7:0]  k_bm_n,

    // what to apply
    input  wire [15:0] take_x,
    input  wire [15:0] take_y,
    input  wire [15:0] take_wh,
    input  wire [7:0]  take_pan,
    input  wire [4:0]  btn_set,
    input  wire [4:0]  btn_clr,
    input  wire [5:0]  axis_block,      // mw- mw+ my- my+ mx- mx+
    input  wire [47:0] key_add,
    input  wire [31:0] key_blk,

    output wire [7:0]  o_data,          // to hs_channel, in place of s_data
    output wire        live             // to hid_track: this packet is being changed
);
    // USB CRC16: poly 0x8005 reflected (0xA001), sent low byte first.
    function [15:0] crc16_byte;
        input [15:0] c;
        input [7:0]  d;
        integer k;
        reg [15:0] r;
        begin
            r = c ^ {8'd0, d};
            for (k = 0; k < 8; k = k + 1)
                r = r[0] ? ((r >> 1) ^ 16'hA001) : (r >> 1);
            crc16_byte = r;
        end
    endfunction

    reg        active;                  // inside a report packet being changed
    reg [1:0]  kind;
    reg [5:0]  len;
    reg [6:0]  idx;                     // payload byte number (0 = first after PID)
    reg        cy_x, cy_y, cy_wh;       // carries from a 16-bit field's low byte
    // CRC of (changed XOR original), from 0.  The last changed byte is folded in a clock
    // after it passed (dreg, dpend), so that the byte path ends at dreg and not behind
    // the CRC as well; dcrc_now is the CRC with that byte in.
    reg [15:0] dcrc;
    reg [7:0]  dreg;
    reg        dpend;
    wire [15:0] dcrc_now = dpend ? crc16_byte(dcrc, dreg) : dcrc;
    reg        dirty;                   // a byte of this packet was changed (set from dreg,
                                        //   two clocks after the byte; read after the CRC)
    reg [2:0]  kslot;                   // next added key to place in the key array

    assign live = active;

    // ---- mouse
    // 8-bit field: add with saturation at -127..127; a blocked direction counts as 0
    function [7:0] sat8;
        input [7:0] phys, add;
        input       blk_pos, blk_neg;
        reg signed [8:0] p, s;
        begin
            p = {phys[7], phys};
            if ((blk_pos && !phys[7] && phys != 8'd0) || (blk_neg && phys[7])) p = 9'sd0;
            s = p + $signed({add[7], add});
            // out of range shows in the top two bits; -128 is not used either
            sat8 = (!s[8] && s[7])                      ? 8'd127 :
                   (s[8] && (!s[7] || s[6:0] == 7'd0))  ? 8'h81  : s[7:0];
        end
    endfunction
    // 16-bit field: the low byte has gone before the sign is known, so only a block of
    // both directions can be applied (TODO: one direction).  No saturation: see
    // hid_add_state.clamp.
    function [8:0] add8;                // {carry, sum}
        input [7:0] a, b;
        input       ci;
        add8 = {1'b0, a} + {1'b0, b} + {8'd0, ci};
    endfunction
    wire [7:0] btn_mask = (m_btn_n >= 5'd8) ? 8'hFF : ((8'd1 << m_btn_n[2:0]) - 8'd1);
    // 12-bit X and Y packed into three bytes: X is byte m_x_off and the low half of the
    // next byte, Y is the high half of that byte (m_y_off = m_x_off + 1) and the byte
    // after it.  The two 16-bit adders do it.  In the shared byte X's high-byte add
    // gives the low half; Y's low-byte add, with its operand moved up four bits so
    // that nothing carries out of the low half, gives the high half and Y's carry.
    wire       p12   = m_x_w == 5'd12 && m_y_w == 5'd12;
    wire       xw2   = m_x_w == 5'd16 || p12;
    wire       yw2   = m_y_w == 5'd16 || p12;
    wire [7:0] ty_lo = p12 ? {take_y[3:0], 4'd0} : take_y[7:0];
    wire [7:0] ty_hi = p12 ? take_y[11:4]        : take_y[15:8];

    // ---- keyboard: where each added (6) and blocked (4) usage goes.
    //   modifier byte   usages 0xE0..0xE7, when the report has one
    //   key bitmap      usages it covers: bit (usage - k_bm_first)
    //   key array       everything else: the usage itself in a free byte
    wire [5:0] pidx       = idx[5:0];
    wire [5:0] k_bm_bytes = k_bm_n[7:3] + {5'd0, |k_bm_n[2:0]};
    wire [5:0] k_bm_rel   = pidx - k_bm_off;
    wire       in_mod     = k_mod_ok && pidx == k_mod_off;
    wire       in_bm      = k_bm_n != 8'd0 && pidx >= k_bm_off && k_bm_rel < k_bm_bytes;
    wire       in_arr     = k_n_keys != 4'd0 && pidx >= k_keys_off &&
                            pidx < k_keys_off + {2'd0, k_n_keys};

    function is_mod(input [7:0] u);     // a modifier that has a bit in the modifier byte
        is_mod = k_mod_ok && u[7:3] == 5'b11100;
    endfunction
    function in_map(input [7:0] u);     // a usage that has a bit in the bitmap
        reg [7:0] d;
        begin
            d = u - k_bm_first;
            in_map = k_bm_n != 8'd0 && u >= k_bm_first && d < k_bm_n;
        end
    endfunction
    function [7:0] mod_bit(input [7:0] u);
        mod_bit = is_mod(u) ? (8'd1 << u[2:0]) : 8'd0;
    endfunction

    // Each added and blocked usage is decoded once, a clock after it changes, so the
    // logic in the byte path is short.
    reg [7:0]  k_set_mod, k_clr_mod;    // modifier bits to set / clear
    reg [5:0]  k_elig;                  // added keys that belong in the key array
    reg [5:0]  ra_map;                  // added key q has a bit in the bitmap ...
    reg [29:0] ra_byte;                 //   in this byte of it ...
    reg [47:0] ra_bit;                  //   and this is the bit
    reg [3:0]  rb_map;                  // the same for the blocked usages
    reg [19:0] rb_byte;
    reg [31:0] rb_bit;
    integer    q;
    reg [7:0]  du, sm, cm;
    always @(posedge clk) begin
        sm = 8'd0;
        cm = 8'd0;
        for (q = 0; q < 6; q = q + 1) begin
            du = key_add[8*q +: 8] - k_bm_first;
            sm = sm | mod_bit(key_add[8*q +: 8]);
            k_elig[q]         <= key_add[8*q +: 8] != 8'd0 && !is_mod(key_add[8*q +: 8]) &&
                                 !in_map(key_add[8*q +: 8]);
            ra_map[q]         <= key_add[8*q +: 8] != 8'd0 && in_map(key_add[8*q +: 8]);
            ra_byte[5*q +: 5] <= du[7:3];
            ra_bit[8*q +: 8]  <= 8'd1 << du[2:0];
        end
        for (q = 0; q < 4; q = q + 1) begin
            du = key_blk[8*q +: 8] - k_bm_first;
            cm = cm | mod_bit(key_blk[8*q +: 8]);
            rb_map[q]         <= key_blk[8*q +: 8] != 8'd0 && in_map(key_blk[8*q +: 8]);
            rb_byte[5*q +: 5] <= du[7:3];
            rb_bit[8*q +: 8]  <= 8'd1 << du[2:0];
        end
        k_set_mod <= sm;
        k_clr_mod <= cm;
    end

    reg [7:0] k_set_bm, k_clr_bm;
    reg [2:0] k_next;                   // first eligible key not placed yet, 6 = none
    integer   r;
    always @(*) begin
        k_set_bm = 8'd0;
        k_clr_bm = 8'd0;
        for (r = 0; r < 6; r = r + 1)
            if (ra_map[r] && {1'b0, ra_byte[5*r +: 5]} == k_bm_rel)
                k_set_bm = k_set_bm | ra_bit[8*r +: 8];
        for (r = 0; r < 4; r = r + 1)
            if (rb_map[r] && {1'b0, rb_byte[5*r +: 5]} == k_bm_rel)
                k_clr_bm = k_clr_bm | rb_bit[8*r +: 8];
        k_next = 3'd6;
        for (r = 5; r >= 0; r = r - 1)
            if (k_elig[r] && r >= kslot) k_next = r;
    end

    // ---- one payload byte, changed
    reg [7:0] b;
    reg [8:0] t;
    integer   j;
    reg       is_blk, add_here;
    wire      x_blk  = axis_block[1:0] == 2'b11;
    wire      y_blk  = axis_block[3:2] == 2'b11;
    wire      wh_blk = axis_block[5:4] == 2'b11;
    // "this byte is the horizontal scroll field", worked out a clock ahead from where
    // idx goes next, so that it adds nothing to the path of the byte
    wire [6:0] idx_n = rst ? idx : s_sop ? 7'd0 :
                       (s_valid && active && idx != 7'd127) ? idx + 7'd1 : idx;
    reg        pan_at;
    always @(posedge clk) pan_at <= m_pan_ok && idx_n == {1'b0, m_pan_off};
    // a report with another ID is not ours: decided on its first byte
    wire [7:0] my_id  = (kind == 2'd2) ? m_id : k_id;
    wire       not_me = idx == 7'd0 && my_id != 8'd0 && s_data != my_id;
    wire       in_pay = idx < {1'b0, len};

    always @(*) begin
        b        = s_data;
        t        = 9'd0;
        is_blk   = 1'b0;
        add_here = 1'b0;
        if (kind == 2'd2) begin
            if (m_btn_n != 5'd0 && pidx == m_btn_off)
                b = (s_data & ~({3'd0, btn_clr} & btn_mask)) | ({3'd0, btn_set} & btn_mask);
            if (m_x_w == 5'd8 && pidx == m_x_off)
                b = sat8(s_data, take_x[7:0], axis_block[0], axis_block[1]);
            if (m_y_w == 5'd8 && pidx == m_y_off)
                b = sat8(s_data, take_y[7:0], axis_block[2], axis_block[3]);
            // the wheel and the horizontal scroll byte share one adder
            if ((m_wh_w == 5'd8 && pidx == m_wh_off) || pan_at)
                b = sat8(s_data, pan_at ? take_pan : take_wh[7:0],
                         axis_block[4] && !pan_at, axis_block[5] && !pan_at);
            if (xw2 && pidx == m_x_off)          begin t = add8(x_blk ? 8'd0 : s_data, take_x[7:0], 1'b0);   b = t[7:0]; end
            if (xw2 && pidx == m_x_off + 6'd1)   begin t = add8(x_blk ? 8'd0 : s_data, take_x[15:8], cy_x);  b = t[7:0]; end
            if (yw2 && pidx == m_y_off) begin
                t = add8(y_blk ? 8'd0 : s_data, ty_lo, 1'b0);
                if (p12) b[7:4] = t[7:4];       // the low half stays X's
                else     b = t[7:0];
            end
            if (yw2 && pidx == m_y_off + 6'd1)   begin t = add8(y_blk ? 8'd0 : s_data, ty_hi, cy_y);  b = t[7:0]; end
            if (m_wh_w == 5'd16 && pidx == m_wh_off)        begin t = add8(wh_blk ? 8'd0 : s_data, take_wh[7:0], 1'b0);  b = t[7:0]; end
            if (m_wh_w == 5'd16 && pidx == m_wh_off + 6'd1) begin t = add8(wh_blk ? 8'd0 : s_data, take_wh[15:8], cy_wh); b = t[7:0]; end
        end else begin
            // a blocked usage is taken out first, then the added ones go in, so adding
            // a key wins over blocking it
            if (in_mod) b = (b & ~k_clr_mod) | k_set_mod;
            if (in_bm)  b = (b & ~k_clr_bm)  | k_set_bm;
            if (in_arr) begin
                for (j = 0; j < 4; j = j + 1)
                    if (key_blk[8*j +: 8] != 8'd0 && key_blk[8*j +: 8] == s_data)
                        is_blk = 1'b1;
                if (is_blk) b = 8'd0;
                // empty slot: put the next added key in.  TODO: skip keys the
                // keyboard already reports, and keep slots packed to the front.
                add_here = (b == 8'd0) && (k_next != 3'd6);
                if (add_here) b = key_add[8*k_next +: 8];
            end
        end
    end

    wire changing = active && s_valid && !not_me;
    assign o_data = !changing                    ? s_data :
                    in_pay                       ? b :
                    (idx == {1'b0, len})         ? s_data ^ dcrc_now[7:0] :
                    (idx == {1'b0, len} + 7'd1)  ? s_data ^ dcrc_now[15:8] :
                    (idx == {1'b0, len} + 7'd2 && dirty) ? ~s_data : s_data;

    always @(posedge clk) begin
        if (rst) begin
            active <= 1'b0;
        end else if (s_sop) begin
            active <= go && (s_data == 8'hC3 || s_data == 8'h4B);
            kind   <= go_kind;
            len    <= go_len;
            idx    <= 7'd0;
            dcrc   <= 16'd0;
            dpend  <= 1'b0;
            dirty  <= 1'b0;
            kslot  <= 3'd0;
            {cy_x, cy_y, cy_wh} <= 3'b000;
        end else begin
            if (dpend) begin
                dcrc  <= dcrc_now;
                dpend <= 1'b0;
                if (dreg != 8'd0) dirty <= 1'b1;
            end
            if (s_valid && active) begin
                if (not_me) active <= 1'b0;
                if (idx != 7'd127) idx <= idx + 7'd1;
                if (in_pay) begin
                    dreg  <= b ^ s_data;
                    dpend <= 1'b1;
                end
                if (kind == 2'd2) begin
                    if (pidx == m_x_off)  cy_x  <= t[8];
                    if (pidx == m_y_off)  cy_y  <= t[8];
                    if (pidx == m_wh_off) cy_wh <= t[8];
                end
                if (kind == 2'd1 && add_here) kslot <= k_next + 3'd1;
            end
        end
    end
endmodule

// -------------------------------------------------------------------------------------
// Wrapper: what usb_relay_core instantiates.  The relay's own link must be high speed.
//
// a_cmd, the command side (from km_cmd, or the testbench):
//   [0] mv_valid  [2:1] mv_kind  [3] mv_now  [19:4] mv_x  [35:20] mv_y
//   [40:36] btn_force_on  [45:41] btn_force_off  [50:46] btn_lock  [56:51] axis_lock
//   [57] key_valid  [59:58] key_class  [75:60] key_usage  [78:76] key_action
//   [82:79] sel_m  [86:83] sel_k: {chosen, entry of the parser's endpoint table} for the
//           mouse and the keyboard to change.  Not chosen = the first one in the table.
//   [100:87] step_cut: the most counts added to one report, per axis, is 16383 less this
// x_ev, for the report stream (app_stream.v); the report bytes that go with it are the
// core's registered copy of d_data_o, one clock after this module's:
//   [0] a report begins  [1] a byte of it  [4:2] its endpoint-table entry
//   [5] the host ACKed it  [6] it was changed or made here  [7] made
//   [23:8] x added  [39:24] y added  [47:40] wheel added  [52:48] buttons held on
// a_stat:
//   [4:0] physical buttons  [5] movement waiting  [21:6] reports changed and ACKed
//   [29:22] reports changed and lost
// -------------------------------------------------------------------------------------
module hid_add_input (
    input  wire         clk,
    input  wire         rst,
    input  wire         clear,          // device gone or being reset
    input  wire         hs_en,          // high-speed relay running
    input  wire         fs_off,         // suspended from high speed: nothing straight in

    input  wire [100:0] a_cmd,
    output wire [29:0]  a_stat,
    output reg  [52:0]  x_ev,
    // the endpoint-table entries input is being added to (chosen, or the first found):
    // usb_sniffer gives their layouts in mouse_map / kbd_map
    output wire [2:0]   use_m_slot,
    output wire [2:0]   use_k_slot,

    // usb_sniffer
    input  wire [127:0] mouse_rpt,
    input  wire [191:0] ep_table,
    input  wire         desc_valid,     // mouse report layout from its report descriptor
    input  wire [53:0]  mouse_map,      //   bit layout: see usb_sniffer
    input  wire [6:0]   pan_map,        //   {byte[5:0], present}: horizontal scroll field
    input  wire         desc_k_valid,   // the same for the keyboard
    input  wire [47:0]  kbd_map,
    input  wire         rpt_end,        // a report packet from the device ended,
    input  wire         rpt_ok,         //   good and new,
    input  wire [2:0]   rpt_slot,       //   on this endpoint-table entry

    // both PHYs' receive streams, as hs_channel sees them
    input  wire         h_sop,
    input  wire         h_valid,
    input  wire [7:0]   h_data,
    input  wire         d_sop,
    input  wire         d_valid,
    input  wire [7:0]   d_data,
    input  wire         d_eop,
    input  wire         d_err,

    // the same streams as the two hs_channels are to see them
    output wire         d_sop_o,        // device -> host: changed and made reports
    output wire         d_valid_o,
    output wire [7:0]   d_data_o,
    output wire         d_eop_o,
    output wire         d_err_o,
    output wire         h_sop_o,        // host -> device
    output wire [7:0]   h_data_o,

    // full / low speed, the device plugged straight in (fsls_add.v)
    input  wire [6:0]   mouse_len,      // payload length of its last good report
    output reg  [151:0] fs_cfg,
    input  wire [2:0]   fs_ev           // toggles, from clk_fast: take, ACKed, lost
);
    wire        mv_valid      = a_cmd[0];
    wire [1:0]  mv_kind       = a_cmd[2:1];
    wire        mv_now        = a_cmd[3];
    wire [15:0] mv_x          = a_cmd[19:4];
    wire [15:0] mv_y          = a_cmd[35:20];
    wire [4:0]  btn_force_on  = a_cmd[40:36];
    wire [4:0]  btn_force_off = a_cmd[45:41];
    wire [4:0]  btn_lock      = a_cmd[50:46];
    wire [5:0]  axis_lock     = a_cmd[56:51];
    wire        key_valid     = a_cmd[57];
    wire [1:0]  key_class     = a_cmd[59:58];
    wire [15:0] key_usage     = a_cmd[75:60];
    wire [2:0]  key_action    = a_cmd[78:76];
    wire [3:0]  sel_m         = a_cmd[82:79];
    wire [3:0]  sel_k         = a_cmd[86:83];
    wire [13:0] step_cut      = a_cmd[100:87];

    wire [7:0]  m_id, k_id;
    wire [5:0]  m_btn_off, m_x_off, m_y_off, m_wh_off, k_mod_off, k_keys_off, k_bm_off;
    wire [4:0]  m_btn_n, m_x_w, m_y_w, m_wh_w;
    wire [3:0]  k_n_keys;
    wire        k_mod_ok;
    wire [7:0]  k_bm_first, k_bm_n;
    wire [15:0] take_x, take_y, take_wh;
    wire [7:0]  take_pan;
    wire        m_pan_ok;
    wire [5:0]  m_pan_off;
    wire [4:0]  btn_set, btn_clr;
    wire [5:0]  axis_block;
    wire [47:0] key_add;
    wire [31:0] key_blk;
    wire        add_moving, add_empty, m_want, k_want, mv_ready, key_ready, take_held_o;
    wire        m_start, m_ack, m_lost, m_hold, go, live;
    wire        s_sop, s_valid, s_eop, s_err;
    wire [7:0]  s_data;
    wire [2:0]  m_slot, k_slot;
    wire [1:0]  go_kind;
    wire [5:0]  go_len;
    wire [15:0] n_changed;
    wire [7:0]  n_lost;
    wire        lay_hold, lay_pend;

    // the device's own buttons, from the mapped mouse's own last report (not from
    // another mouse, or another report ID on the same endpoint)
    wire [7:0]  phys_byte = mouse_rpt[8*m_btn_off[3:0] +: 8];
    wire [4:0]  phys_btn  = (m_btn_n != 5'd0 && m_btn_off < 6'd16) ? phys_byte[4:0] : 5'd0;
    reg  [4:0]  phys_q;
    always @(posedge clk)
        if (rst || clear) phys_q <= 5'd0;
        else if (rpt_end && rpt_ok && fs_have && rpt_slot == m_slot &&
                 (m_id == 8'd0 || mouse_rpt[7:0] == m_id))
            phys_q <= phys_btn;
    assign a_stat = {n_lost, n_changed, add_moving, phys_q};

    hid_map u_map (
        .clk(clk), .rst(rst), .clear(clear),
        .desc_valid(desc_valid), .desc_m_id(mouse_map[8:1]),
        .desc_m_btn_off(mouse_map[14:9]),  .desc_m_btn_n(mouse_map[19:15]),
        .desc_m_x_off(mouse_map[25:20]),   .desc_m_x_w(mouse_map[30:26]),
        .desc_m_y_off(mouse_map[36:31]),   .desc_m_y_w(mouse_map[41:37]),
        .desc_m_wh_off(mouse_map[47:42]),  .desc_m_wh_w(mouse_map[52:48]),
        .desc_m_pan_ok(pan_map[0]),        .desc_m_pan_off(pan_map[6:1]),
        .m_id(m_id), .m_btn_off(m_btn_off), .m_btn_n(m_btn_n), .m_x_off(m_x_off), .m_x_w(m_x_w),
        .m_y_off(m_y_off), .m_y_w(m_y_w), .m_wh_off(m_wh_off), .m_wh_w(m_wh_w),
        .m_pan_ok(m_pan_ok), .m_pan_off(m_pan_off),
        .desc_k_valid(desc_k_valid), .desc_k_id(kbd_map[8:1]), .desc_k_mod_ok(kbd_map[9]),
        .desc_k_mod_off(kbd_map[15:10]), .desc_k_keys_off(kbd_map[21:16]), .desc_k_n_keys(kbd_map[25:22]),
        .desc_k_bm_off(kbd_map[31:26]), .desc_k_bm_first(kbd_map[39:32]), .desc_k_bm_n(kbd_map[47:40]),
        .k_id(k_id), .k_mod_ok(k_mod_ok), .k_mod_off(k_mod_off),
        .k_keys_off(k_keys_off), .k_n_keys(k_n_keys),
        .k_bm_off(k_bm_off), .k_bm_first(k_bm_first), .k_bm_n(k_bm_n),
        .desc_known(mouse_map[0]), .desc_k_known(kbd_map[0]),
        .hold(lay_hold), .lay_pend(lay_pend)
    );
    assign use_m_slot = m_slot;
    assign use_k_slot = k_slot;

    hid_add_state u_state (
        .clk(clk), .rst(rst), .clear(clear),
        .mv_valid(mv_valid), .mv_ready(mv_ready), .mv_kind(mv_kind), .mv_now(mv_now),
        .mv_x(mv_x), .mv_y(mv_y),
        .btn_force_on(btn_force_on), .btn_force_off(btn_force_off), .btn_lock(btn_lock),
        .axis_lock(axis_lock),
        .key_valid(key_valid), .key_ready(key_ready), .key_class(key_class),
        .key_usage(key_usage), .key_action(key_action),
        .m_x_w(m_x_w), .m_y_w(m_y_w), .m_wh_w(m_wh_w), .m_pan_ok(m_pan_ok), .step_cut(step_cut),
        .m_start(m_start | fs_p[0]), .m_ack(m_ack | fs_p[1]), .m_lost(m_lost | fs_p[2]),
        .m_hold(m_hold),
        .take_x(take_x), .take_y(take_y), .take_wh(take_wh), .take_pan(take_pan),
        .add_moving(add_moving), .add_empty(add_empty),
        .m_want(m_want), .k_want(k_want), .take_held_o(take_held_o),
        .btn_set(btn_set), .btn_clr(btn_clr), .axis_block(axis_block),
        .key_add(key_add), .key_blk(key_blk)
    );

    // ---- full / low speed: events in, settings out
    reg [2:0] fs_s0, fs_s1, fs_s2;
    always @(posedge clk) begin
        fs_s0 <= fs_ev;
        fs_s1 <= fs_s0;
        fs_s2 <= fs_s1;
    end
    wire [2:0] fs_p = (rst || clear) ? 3'd0 : (fs_s1 ^ fs_s2);

    wire [23:0] fs_e    = ep_table[24*m_slot +: 24];
    wire        fs_have = fs_e[23] && fs_e[22] && fs_e[21:20] == 2'd2;
    wire        fs_on   = !hs_en && !clear && !fs_off;
    // the payload length of the mapped mouse report: a report with another ID on the
    // same endpoint must not set the length the straight-in path sends
    reg  [6:0] fs_len;
    always @(posedge clk) begin
        if (rst || clear)
            fs_len <= 7'd0;
        else if (rpt_end && rpt_ok && rpt_slot == m_slot &&
                 (m_id == 8'd0 || mouse_rpt[7:0] == m_id))
            fs_len <= mouse_len;
    end
    always @(posedge clk) begin
        fs_cfg <= {take_pan, m_pan_ok, m_pan_off,
                   fs_on && fs_have,
                   fs_on && fs_have && add_moving,
                   axis_block, btn_clr, btn_set, take_wh, take_y, take_x,
                   m_wh_w, m_wh_off, m_y_w, m_y_off, m_x_w, m_x_off, m_btn_n, m_btn_off,
                   m_id, fs_e[19:13], fs_e[12:9], fs_len,
                   fs_on && fs_have && m_want};
    end

    // ---- high speed: every HID report is held for one poll (hid_hold.v) and changed
    // on its way out (hid_hs_rewrite)
    wire        ev_start, ev_byte, ev_commit, ev_mod, ev_made, ev_add, m_have;
    wire [2:0]  ev_slot;
    wire [4:0]  ov_btn_set, ov_btn_clr;
    wire [47:0] ov_key_add;
    wire [31:0] ov_key_blk;

    hid_hold u_hold (
        .clk(clk), .rst(rst), .en(hs_en),
        .h_sop(h_sop), .h_valid(h_valid), .h_data(h_data),
        .d_sop(d_sop), .d_valid(d_valid), .d_data(d_data), .d_eop(d_eop), .d_err(d_err),
        .ep_table(ep_table), .sel_m(sel_m), .sel_k(sel_k),
        .m_id(m_id), .k_id(k_id), .m_btn_off(m_btn_off), .m_btn_n(m_btn_n),
        .m_x_off(m_x_off), .m_y_off(m_y_off), .m_p12(m_x_w == 5'd12 && m_y_w == 5'd12),
        .add_moving(add_moving), .add_empty(add_empty), .m_want(m_want), .k_want(k_want),
        .btn_set(btn_set), .btn_clr(btn_clr), .key_add(key_add), .key_blk(key_blk),
        .lay_pend(lay_pend), .lay_hold(lay_hold),
        .s_sop(s_sop), .s_valid(s_valid), .s_data(s_data), .s_eop(s_eop), .s_err(s_err),
        .go(go), .go_kind(go_kind), .go_len(go_len),
        .ov_btn_set(ov_btn_set), .ov_btn_clr(ov_btn_clr),
        .ov_key_add(ov_key_add), .ov_key_blk(ov_key_blk),
        .h_sop_o(h_sop_o), .h_data_o(h_data_o),
        .m_start(m_start), .m_ack(m_ack), .m_lost(m_lost), .m_hold(m_hold),
        .ev_start(ev_start), .ev_byte(ev_byte), .ev_commit(ev_commit), .ev_mod(ev_mod),
        .ev_made(ev_made), .ev_add(ev_add), .ev_slot(ev_slot),
        .m_slot(m_slot), .k_slot(k_slot), .m_have_o(m_have),
        .n_changed(n_changed), .n_lost(n_lost)
    );

    // for the report stream
    always @(posedge clk) begin
        if (rst) x_ev <= 53'd0;
        else     x_ev <= {btn_set, ev_add ? take_wh[7:0] : 8'd0, ev_add ? take_y : 16'd0,
                          ev_add ? take_x : 16'd0, ev_made, ev_mod, ev_commit, ev_slot,
                          ev_byte, ev_start};
    end

    assign d_sop_o   = s_sop;
    assign d_valid_o = s_valid;
    assign d_eop_o   = s_eop;
    assign d_err_o   = s_err;

    // buttons and keys as hid_hold took them when the packet started
    hid_hs_rewrite u_rw (
        .clk(clk), .rst(rst),
        .s_sop(s_sop), .s_valid(s_valid), .s_data(s_data),
        .go(go), .go_kind(go_kind), .go_len(go_len),
        .m_id(m_id), .m_btn_off(m_btn_off), .m_btn_n(m_btn_n), .m_x_off(m_x_off), .m_x_w(m_x_w),
        .m_y_off(m_y_off), .m_y_w(m_y_w), .m_wh_off(m_wh_off), .m_wh_w(m_wh_w),
        .m_pan_ok(m_pan_ok), .m_pan_off(m_pan_off),
        .k_id(k_id), .k_mod_ok(k_mod_ok), .k_mod_off(k_mod_off), .k_keys_off(k_keys_off),
        .k_n_keys(k_n_keys), .k_bm_off(k_bm_off), .k_bm_first(k_bm_first), .k_bm_n(k_bm_n),
        .take_x(take_x), .take_y(take_y), .take_wh(take_wh), .take_pan(take_pan),
        .btn_set(ov_btn_set), .btn_clr(ov_btn_clr), .axis_block(axis_block),
        .key_add(ov_key_add), .key_blk(ov_key_blk),
        .o_data(d_data_o), .live(live)
    );
endmodule

`default_nettype wire
