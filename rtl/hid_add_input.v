// hid_add_input.v  -  changing mouse and keyboard reports as they pass
//
// STATUS: high speed, and full/low-speed devices behind a high-speed hub (split
// transactions).  A full/low-speed mouse plugged straight in is changed by fsls_add.v,
// beside the repeater; this file keeps what is waiting to be added for it too.
// Simulated (sim/test_hid_rewrite.py for the rewrite alone, sim/test_add_hs.py,
// sim/test_add_kbd.py, sim/test_add_split.py and sim/test_add_fsls.py through the whole
// relay).  Never run on hardware.
// Plan: docs/ADDING-INPUT-DESIGN.md.
//
// Where it sits (clk60 domain):
//
//   commands (a_cmd) ---------------------------> hid_add_state --take values, keys-->
//                                                      ^   |
//   host PHY bytes  --IN token, ACK--> hid_track ------+   |   start / ack / lost
//   device PHY bytes ------------------^    | go, length   v
//   device PHY bytes ----------------------------> hid_hs_rewrite --> hs_channel --> host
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
//   hid_track       finds the report packets: the host's IN token to the report
//                   endpoint, the device's DATA packet after it, the host's ACK.
//   hid_hs_rewrite  changes report bytes in the clock they pass (add to X/Y/wheel,
//                   set/clear buttons, insert/remove keys) and puts the CRC16 of the
//                   changed packet where the device's was.  Nothing is held back.
//   hid_idle        an idle device answers NAK, so there is no report to change.  This
//                   puts a report of its own in place of the NAK, which then goes
//                   through hid_hs_rewrite like any other; keeps the host's ACK for it
//                   from the device; and keeps the DATA0/DATA1 sequence right.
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
    input  wire        mv_now,          // TODO: spreading over reports (curves) ignored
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
    reg               take_void;        // "discard pending" came while a take was on the wire
    reg               take_held;        // the take is kept for the next report (m_hold)

    assign mv_ready   = 1'b1;
    assign key_ready  = 1'b1;
    assign btn_set    = btn_force_on;
    assign btn_clr    = btn_force_off | btn_lock;
    assign axis_block = axis_lock;
    assign m_want     = add_moving || (btn_set != 5'd0) || (btn_clr != 5'd0) || (axis_block != 6'd0);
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
    assign add_moving = (cw_x  != 5'd0 && acc_x  != 0) || (cw_y != 5'd0 && acc_y != 0) ||
                        (cw_wh != 5'd0 && acc_wh != 0) || (m_pan_ok && acc_pan != 0);

    integer i;
    reg     placed;
    reg signed [31:0] nx, ny, nw;
    reg signed [31:0] np;
    wire    discard = mv_valid && mv_kind == 2'd3;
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
        end else begin
            acc_x <= nx;  acc_y <= ny;  acc_wh <= nw;  acc_pan <= np;

            // report cycle
            // A discard in the clock of m_start or m_hold counts for the take that is
            // on its way: it goes out as latched and is not owed afterwards.
            if (m_start) begin
                if (!take_held) begin
                    take_x    <= clamp(acc_x,  cw_x,  lim16, lim12, lim8);
                    take_y    <= clamp(acc_y,  cw_y,  lim16, lim12, lim8);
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
// High-speed packet tracker.  Watches both PHYs' receive streams as hs_channel sees them
// and says which device packet is a mouse or keyboard report, and what became of it.
//
//   host:   IN token to the mouse's (or keyboard's) report endpoint     -> armed
//   device: DATA0 / DATA1                                               -> the report
//           anything else (NAK, STALL), or nothing                      -> not this time
//   host:   ACK                                                         -> the report counted
//           anything else                                               -> it did not
//
// Which endpoint: the first configured mouse entry and the first configured keyboard
// entry of usb_parser's endpoint table.
//
// The token is decoded here, straight from the host PHY's bytes, not taken from
// usb_parser: the answer has to be known before the device's packet starts, and the
// parser only knows at the end of the token.
//
// Report length.  The rewrite replaces the two CRC bytes at a known position, so the
// payload length has to be known before the packet arrives.  It is learned: the length
// of the last report (with the mapped report ID, if the device uses IDs) that went by
// unchanged and was ACKed.  Until one has, nothing is changed.  If a report turns out
// to have another length, the host sees a bad CRC and drops it, the device sends it
// again at the next poll, and the length is learned again before anything else is
// changed.
// -------------------------------------------------------------------------------------
module hid_track (
    input  wire         clk,
    input  wire         rst,
    input  wire         en,             // high-speed relay running

    input  wire         h_sop,          // host side PHY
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
    input  wire [7:0]   m_id,           // report IDs from the map, 0 = none
    input  wire [7:0]   k_id,
    input  wire         m_want,         // there is something to put in a mouse report
    input  wire         k_want,
    input  wire         rw_live,        // hid_hs_rewrite is still changing the current packet
    input  wire         d_made,         // with d_sop: this packet was made by hid_idle
    input  wire         rpt_end,        // usb_parser: a report packet from the device ended,
    input  wire         rpt_ok,         //   good CRC and not a repeat of the one before,
    input  wire [2:0]   rpt_slot,       //   on this endpoint-table entry
    input  wire         lay_pend,       // hid_map: a new layout is arriving or waiting
    output wire         lay_hold,       // a report is on its way: hid_map keeps its layout
    output wire         settle,         // the chosen entry's layout is still on its way

    output reg          arm_csp,        // the last IN token came after a complete-split
    output wire [1:0]   ss_hit,         // this host byte ends a start-split's IN token to this endpoint
    output reg          sp_good,        // strobe: the device's report that just passed counts
                                        //   as delivered (split: there is no ACK to see)
    output reg          ev_add,         // with ev_commit: that report carried the take
    output wire [1:0]   arm_kind,       // the next device packet answers a poll of this endpoint
    output wire [1:0]   tk_hit,         // this host byte ends an IN token to this endpoint
    output reg  [1:0]   ackd,           // strobe: a changed report of this kind was ACKed
    output wire [1:0]   ep_have,        // {mouse, keyboard} endpoint known and configured
    output reg  [2:0]   m_slot,         // endpoint-table entry of that mouse / keyboard
    output reg  [2:0]   k_slot,
    output reg  [2:0]   arm_slot,       // entry the last IN token was for ...
    output reg          arm_slot_v,     //   if it was for one
    output reg  [7:0]   slot_ok,        // entry is a configured endpoint
    output wire         ev_start,       // for the report stream: a report on entry arm_slot begins,
    output wire         ev_byte,        //   a byte of it (after the PID, CRC included),
    output reg          ev_commit,      //   the host ACKed it,
    output reg          ev_mod,         //   and it was one that was changed or made here
    output wire         go,             // the device packet that starts next is to be changed
    output wire [1:0]   go_kind,        //   1 keyboard, 2 mouse
    output wire [5:0]   go_len,         //   its payload length
    output reg          m_start,        // strobes for hid_add_state
    output reg          m_ack,
    output reg          m_lost,
    output reg          m_hold,
    output reg  [15:0]  n_changed,      // reports changed and ACKed
    output reg  [7:0]   n_lost          // reports changed and not ACKed, or of the wrong length
);
    localparam [7:0] PID_IN = 8'h69, PID_DATA0 = 8'hC3, PID_DATA1 = 8'h4B, PID_ACK = 8'hD2,
                     PID_SPLIT = 8'h78, PID_MDATA = 8'h0F;
    localparam [1:0] K_KBD = 2'd1, K_MOUSE = 2'd2;

    // ---- which endpoints.  Registered, with the CRC5 their IN token must carry, so
    // that the match on the host's token bytes is short.
    reg        m_have, k_have, same_ep;
    reg [6:0]  m_addr, k_addr;
    reg [3:0]  m_ep, k_ep;
    reg [4:0]  m_crc, k_crc;
    reg        n_m_have, n_k_have;
    reg [6:0]  n_m_addr, n_k_addr;
    reg [3:0]  n_m_ep, n_k_ep;
    reg [2:0]  n_m_slot, n_k_slot;
    integer    i;
    wire [23:0] e_m = ep_table[24*sel_m[2:0] +: 24];
    wire [23:0] e_k = ep_table[24*sel_k[2:0] +: 24];
    always @(*) begin : pick
        n_m_have = 1'b0;  n_m_addr = 7'd0;  n_m_ep = 4'd0;
        n_k_have = 1'b0;  n_k_addr = 7'd0;  n_k_ep = 4'd0;
        n_m_slot = 3'd0;  n_k_slot = 3'd0;
        for (i = 7; i >= 0; i = i - 1)
            if (ep_table[24*i + 23] && ep_table[24*i + 22]) begin
                if (ep_table[24*i + 20 +: 2] == K_MOUSE) begin
                    n_m_have = 1'b1;  n_m_addr = ep_table[24*i + 13 +: 7];  n_m_ep = ep_table[24*i + 9 +: 4];
                    n_m_slot = i;
                end
                if (ep_table[24*i + 20 +: 2] == K_KBD) begin
                    n_k_have = 1'b1;  n_k_addr = ep_table[24*i + 13 +: 7];  n_k_ep = ep_table[24*i + 9 +: 4];
                    n_k_slot = i;
                end
            end
        // a chosen entry replaces the first one found; if it is not (or no longer) a
        // configured endpoint of that kind, nothing is changed for that kind
        if (sel_m[3]) begin
            n_m_have = e_m[23] && e_m[22] && e_m[21:20] == K_MOUSE;
            n_m_slot = sel_m[2:0];
            n_m_addr = e_m[19:13];  n_m_ep = e_m[12:9];
        end
        if (sel_k[3]) begin
            n_k_have = e_k[23] && e_k[22] && e_k[21:20] == K_KBD;
            n_k_slot = sel_k[2:0];
            n_k_addr = e_k[19:13];  n_k_ep = e_k[12:9];
        end
    end

    function [4:0] crc5_11(input [10:0] d);     // as sent: bit 0 first
        integer n;
        reg [4:0] c;
        begin
            c = 5'h1F;
            for (n = 0; n < 11; n = n + 1)
                c = (c[0] ^ d[n]) ? ((c >> 1) ^ 5'h14) : (c >> 1);
            crc5_11 = ~c;
        end
    endfunction

    // ---- token
    always @(posedge clk) begin
        m_have  <= n_m_have;  m_addr <= n_m_addr;  m_ep <= n_m_ep;
        k_have  <= n_k_have;  k_addr <= n_k_addr;  k_ep <= n_k_ep;
        m_crc   <= crc5_11({n_m_ep, n_m_addr});
        k_crc   <= crc5_11({n_k_ep, n_k_addr});
        same_ep <= n_m_have && n_k_addr == n_m_addr && n_k_ep == n_m_ep;
        m_slot  <= n_m_slot;  k_slot <= n_k_slot;
    end

    // which entry an IN token is for, whatever its kind: worked out the clock after the
    // token, long before the device answers
    reg        sp_sc;                   // SC bit of the SPLIT packet going by
    reg        sp_tok;                  // the host packet before this one was a SPLIT ...
    reg        sp_tsc;                  //   a complete-split
    reg [10:0] tq;
    reg        tq_v, tq_ss;
    // Split transactions: an entry whose report came in pieces (the hub answers MDATA
    // for all but the last piece) is left alone until its next start-split.
    reg [7:0]  sp_md;
    integer    e;
    always @(posedge clk) begin
        tq_v <= 1'b0;
        for (e = 0; e < 8; e = e + 1)
            slot_ok[e] <= ep_table[24*e + 23] && ep_table[24*e + 22];
        if (rst || !en) begin
            arm_slot_v <= 1'b0;
            sp_md      <= 8'd0;
        end else begin
            if (h_sop) arm_slot_v <= 1'b0;
            if (tk_now) begin
                tq    <= {tk_addr, tk_ep};
                tq_v  <= 1'b1;
                tq_ss <= sp_tok && !sp_tsc;
            end
            if (tq_v)
                for (e = 0; e < 8; e = e + 1)
                    if (slot_ok[e] && ep_table[24*e + 9 +: 11] == tq) begin
                        arm_slot   <= e;
                        arm_slot_v <= 1'b1;
                        if (tq_ss) sp_md[e] <= 1'b0;
                    end
            if (d_sop && arm_slot_v && arm_csp && d_data == PID_MDATA) sp_md[arm_slot] <= 1'b1;
        end
    end
    reg [7:0]  tk_pid, tk_b1;
    reg [1:0]  tk_n;
    wire [6:0] tk_addr = tk_b1[6:0];
    wire [3:0] tk_ep   = {h_data[2:0], tk_b1[7]};
    wire       tk_now  = h_valid && tk_n == 2'd1 && tk_pid == PID_IN;
    wire       tk_m    = tk_now && m_have && tk_addr == m_addr && tk_ep == m_ep &&
                         h_data[7:3] == m_crc;
    wire       tk_k    = tk_now && k_have && tk_addr == k_addr && tk_ep == k_ep &&
                         h_data[7:3] == k_crc && !same_ep;

    // ---- state
    reg [1:0]  armed;                   // kind of the report the next device packet may be
    reg        arm_mod;                 //   and it is to be changed
    reg        flying;                  // inside that device packet
    reg [1:0]  cur;
    reg        cur_mod;
    reg [6:0]  cnt;                     // bytes after its PID
    reg [7:0]  first;
    reg [1:0]  wait_ack;                // kind of the report the host is to ACK
    reg        wa_mod;
    reg [5:0]  wa_len;
    reg        take_out;                // m_start given, no m_ack / m_lost / m_hold yet
    reg        take_wire;               //   and the take has gone out in a report
    reg        m_len_ok, k_len_ok;
    reg [5:0]  m_len, k_len;
    // Every entry's last ACKed report: its length and first byte.  Kept for all of them,
    // so that an endpoint chosen later needs no report of its own first.
    reg [7:0]  sl_ok;
    reg [5:0]  sl_len [0:7];
    reg [7:0]  sl_first [0:7];
    reg [2:0]  cur_slot, wa_slot;
    reg        wa_any;
    reg [5:0]  wa_alen;
    reg [7:0]  wa_first;
    integer    se;

    // ---- split transactions (a full- or low-speed device behind a high-speed hub).
    // The host sends SPLIT + IN.  After a start-split nothing comes back; the report
    // (or NAK, NYET, MDATA) answers a later complete-split, and the host sends no ACK
    // for it: the hub has already ACKed the device.  So:
    //   - "the host took it" is usb_parser's word that the device's packet was good
    //     and new (rpt_end, rpt_ok), a few clocks after the packet; for a report made
    //     here it is the end of that report
    //   - the take is only held then (m_hold): if the host did not get the packet it
    //     asks again with another complete-split, the same report comes again and has
    //     to carry the same take.  It is settled (m_ack) at the next start-split to
    //     the endpoint, which is the host moving on.
    // The SPLIT packet's own CRC is not checked here; the hub checks it.
    reg        cur_sp, cur_made;        // the device packet going by answers a complete-split / was made here
    reg        wa_sp, wa_made;
    reg        sp_take;                 // a held take waits for the next start-split
    reg [1:0]  sp_owed;                 // {mouse, keyboard}: a made report waits for it too
    assign ss_hit = !(sp_tok && !sp_tsc) ? 2'd0 : tk_m ? K_MOUSE : tk_k ? K_KBD : 2'd0;
    wire       v_now  = wa_sp && (wa_made || (rpt_end && rpt_slot == wa_slot));
    wire       fin    = h_sop || v_now;
    wire       fin_ok = h_sop ? h_data == PID_ACK : (wa_made || rpt_ok);
    wire       wa_kb  = wait_ack == K_MOUSE;       // index into sp_owed

    assign arm_kind = armed;
    assign ev_start = en && d_sop && is_data && (armed != 2'd0 || arm_slot_v);
    assign ev_byte  = d_valid && flying;
    assign tk_hit   = tk_m ? K_MOUSE : tk_k ? K_KBD : 2'd0;
    assign ep_have  = {m_have, k_have};
    assign go      = armed != 2'd0 && arm_mod;
    assign go_kind = armed;
    assign go_len  = (armed == K_MOUSE) ? m_len : k_len;

    wire [6:0] payload = cnt - 7'd2;
    wire [7:0] cur_id  = (cur == K_MOUSE) ? m_id : k_id;
    wire [5:0] cur_len = (cur == K_MOUSE) ? m_len : k_len;
    wire       is_data = d_data == PID_DATA0 || d_data == PID_DATA1;

    reg [2:0] m_slot_q, k_slot_q;
    reg [2:0] m_set, k_set;             // not 0: the chosen entry's layout is still on its way
    assign lay_hold = armed != 2'd0 || flying || wait_ack != 2'd0 || wa_any;
    assign settle   = m_set != 3'd0 || k_set != 3'd0;
    // this poll's report is to be changed
    wire m_arm = m_want && m_len_ok && m_set == 3'd0 && m_slot == m_slot_q && !lay_pend &&
                 !(sp_tok && sp_md[m_slot]);
    wire k_arm = k_want && k_len_ok && k_set == 3'd0 && k_slot == k_slot_q && !lay_pend &&
                 !(sp_tok && sp_md[k_slot]);
    always @(posedge clk) begin
        m_slot_q <= m_slot;
        k_slot_q <= k_slot;
        m_start <= 1'b0;
        m_ack   <= 1'b0;
        m_lost  <= 1'b0;
        m_hold  <= 1'b0;
        ackd    <= 2'd0;
        ev_commit <= 1'b0;
        ev_add    <= 1'b0;
        sp_good   <= 1'b0;

        if (rst || !en) begin
            tk_n <= 2'd3;  armed <= 2'd0;  arm_mod <= 1'b0;  flying <= 1'b0;
            wait_ack <= 2'd0;  take_out <= 1'b0;
            m_len_ok <= 1'b0;  k_len_ok <= 1'b0;  m_set <= 3'd0;  k_set <= 3'd0;
            sl_ok <= 8'd0;  wa_any <= 1'b0;
            sp_tok <= 1'b0;  arm_csp <= 1'b0;  wa_sp <= 1'b0;  sp_take <= 1'b0;  sp_owed <= 2'd0;
            tk_pid <= 8'd0;
            if (rst) begin
                n_changed <= 16'd0;  n_lost <= 8'd0;
            end
            if (take_out) m_lost <= 1'b1;
        end else begin
            // ---- device side
            if (d_sop) begin
                armed  <= 2'd0;
                flying <= 1'b0;
                cur_sp   <= arm_csp;
                cur_made <= d_made;
                if (armed != 2'd0 && is_data) begin
                    flying  <= 1'b1;
                    cur     <= armed;
                    cur_mod <= arm_mod;
                    cnt     <= 7'd0;
                    if (take_out) take_wire <= 1'b1;
                end else if (take_out) begin            // NAK, STALL: no report this time
                    take_out <= 1'b0;
                    m_lost   <= 1'b1;
                end
                // a report of an endpoint that is not the chosen one: only watched
                if (armed == 2'd0 && arm_slot_v && is_data) begin
                    flying  <= 1'b1;
                    cur     <= 2'd0;
                    cur_mod <= 1'b0;
                    cnt     <= 7'd0;
                end
                cur_slot <= arm_slot;
            end
            if (d_valid && flying) begin
                if (cnt == 7'd0) first <= d_data;
                if (cnt != 7'd127) cnt <= cnt + 7'd1;
            end
            if (d_eop && flying) begin
                flying <= 1'b0;
                if (cur_mod) begin
                    if (!d_err && rw_live && payload == {1'b0, cur_len}) begin
                        wait_ack <= cur;
                        wa_mod   <= 1'b1;
                        wa_slot  <= cur_slot;
                        wa_sp    <= cur_sp;
                        wa_made  <= cur_made;
                    end else begin
                        // wrong length (the host will see a bad CRC), or a report with
                        // another ID that was left alone
                        if (rw_live) begin
                            if (cur == K_MOUSE) m_len_ok <= 1'b0; else k_len_ok <= 1'b0;
                            sl_ok[cur_slot] <= 1'b0;
                            if (n_lost != 8'hFF) n_lost <= n_lost + 8'd1;
                        end else if (!d_err && cnt >= 7'd3 && cnt <= 7'd65 &&
                                     !(cur_sp && sp_md[cur_slot])) begin
                            // another report ID, passed unchanged: still part of the
                            // stream, and behind a hub it counts for the split
                            wa_sp    <= cur_sp;
                            wa_made  <= 1'b0;
                            wa_any   <= arm_slot_v;
                            wa_slot  <= cur_slot;
                            wa_alen  <= payload[5:0];
                            wa_first <= first;
                        end
                        // a receive error may or may not reach the host as one; a
                        // wrong length always gives it a bad CRC
                        if (take_out) begin
                            take_out <= 1'b0;
                            if (d_err) begin
                                m_hold <= 1'b1;
                                if (cur_sp) sp_take <= 1'b1;
                            end else begin
                                m_lost <= 1'b1;
                            end
                        end
                    end
                end else if (!d_err && cnt >= 7'd3 && cnt <= 7'd65 && !(cur_sp && sp_md[cur_slot])) begin
                    wa_sp    <= cur_sp;
                    wa_made  <= 1'b0;
                    wa_any   <= arm_slot_v;             // unchanged: learn its length if ACKed
                    wa_slot  <= cur_slot;
                    wa_alen  <= payload[5:0];
                    wa_first <= first;
                    if (cur != 2'd0 && (cur_id == 8'd0 || first == cur_id)) begin
                        wait_ack <= cur;
                        wa_mod   <= 1'b0;
                        wa_len   <= payload[5:0];
                    end
                end
            end

            // ---- what became of the report: the host's next packet, or (split) the
            // parser's word on the device's packet
            if (fin) begin
                wait_ack <= 2'd0;
                wa_any   <= 1'b0;
                wa_sp    <= 1'b0;
                if ((wa_any || (wait_ack != 2'd0 && wa_mod)) && fin_ok &&
                    !(v_now && wa_made && sp_owed[wa_kb])) begin
                    ev_commit <= 1'b1;
                    ev_mod    <= wait_ack != 2'd0 && wa_mod;
                end
                if (wa_any && fin_ok) begin
                    sl_ok[wa_slot]    <= 1'b1;
                    sl_len[wa_slot]   <= wa_alen;
                    sl_first[wa_slot] <= wa_first;
                end
                if (v_now && !wa_made && fin_ok) sp_good <= 1'b1;
                if (wait_ack != 2'd0 && fin_ok) begin
                    if (wa_mod) begin
                        if (v_now && wa_made) begin
                            // made here, split: the rest waits for the next start-split
                            if (!sp_owed[wa_kb] && n_changed != 16'hFFFF) n_changed <= n_changed + 16'd1;
                            sp_owed[wa_kb] <= 1'b1;
                        end else begin
                            ackd <= wait_ack;
                            if (n_changed != 16'hFFFF) n_changed <= n_changed + 16'd1;
                        end
                        if (take_out) begin
                            take_out <= 1'b0;
                            ev_add   <= 1'b1;
                            if (v_now) begin
                                m_hold  <= 1'b1;
                                sp_take <= 1'b1;
                            end else begin
                                m_ack <= 1'b1;
                            end
                        end
                    end else if (wait_ack == K_MOUSE) begin
                        m_len_ok <= 1'b1;  m_len <= wa_len;
                    end else begin
                        k_len_ok <= 1'b1;  k_len <= wa_len;
                    end
                end else begin
                    if (wait_ack != 2'd0 && wa_mod && !v_now && n_lost != 8'hFF) n_lost <= n_lost + 8'd1;
                    if (take_out) begin
                        take_out <= 1'b0;
                        if (v_now) begin
                            m_lost <= 1'b1;             // bad, or the repeat of a report whose take is held
                        end else if (take_wire) begin
                            m_hold <= 1'b1;
                            if (cur_sp) sp_take <= 1'b1;
                        end else begin
                            m_lost <= 1'b1;
                        end
                    end
                end
            end

            // ---- host side
            if (h_sop) begin
                tk_pid   <= h_data;
                tk_n     <= 2'd0;
                armed    <= 2'd0;
                sp_tok   <= tk_pid == PID_SPLIT;
                sp_tsc   <= sp_sc;
            end else if (h_valid) begin
                if (tk_n == 2'd0) begin
                    tk_b1 <= h_data;
                    sp_sc <= h_data[7];
                end
                if (tk_n != 2'd3) tk_n <= tk_n + 2'd1;
                if (tk_now) arm_csp <= sp_tok && sp_tsc;
                if (tk_m && sp_tok && !sp_tsc) begin
                    // start-split: nothing comes back now.  The host has moved on from
                    // the last report on this endpoint.
                    if (sp_owed[1]) ackd <= K_MOUSE;
                    sp_owed[1] <= 1'b0;
                    if (sp_take) m_ack <= 1'b1;
                    sp_take <= 1'b0;
                end else if (tk_m) begin
                    armed   <= K_MOUSE;
                    arm_mod <= m_arm;
                    if (m_arm) begin
                        m_start   <= 1'b1;
                        take_out  <= 1'b1;
                        take_wire <= 1'b0;
                    end
                end else if (tk_k && sp_tok && !sp_tsc) begin
                    if (sp_owed[0]) ackd <= K_KBD;
                    sp_owed[0] <= 1'b0;
                end else if (tk_k) begin
                    armed   <= K_KBD;
                    arm_mod <= k_arm;
                end
            end
            // a held take whose endpoint is no longer the chosen one: it went out, count it
            if (sp_take && (m_slot != m_slot_q || !m_have)) begin
                m_ack   <= 1'b1;
                sp_take <= 1'b0;
            end
            if (sp_owed[0] && (k_slot != k_slot_q || !k_have)) begin
                ackd <= K_KBD;
                sp_owed[0] <= 1'b0;
            end
            if (sp_owed[1] && (m_slot != m_slot_q || !m_have)) begin
                ackd <= K_MOUSE;
                sp_owed[1] <= 1'b0;
            end
            // Another endpoint was chosen, or a new layout came for the chosen one.  The
            // layout follows m_slot / k_slot a few clocks later (usb_sniffer's store,
            // then hid_map), and later still when a report is on its way (lay_hold).
            // Nothing is changed until it is there; then the report length is the one
            // last seen on that entry, if that report began with the layout's report ID.
            if (m_slot != m_slot_q) begin
                m_set <= 3'd5;
            end else if (lay_pend) begin
                if (m_set == 3'd0) m_set <= 3'd1;
            end else if (m_set > 3'd1) begin
                m_set <= m_set - 3'd1;
            end else if (m_set == 3'd1 && !lay_hold) begin
                m_set    <= 3'd0;
                m_len_ok <= sl_ok[m_slot] && (m_id == 8'd0 || sl_first[m_slot] == m_id);
                m_len    <= sl_len[m_slot];
            end
            if (k_slot != k_slot_q) begin
                k_set <= 3'd5;
            end else if (lay_pend) begin
                if (k_set == 3'd0) k_set <= 3'd1;
            end else if (k_set > 3'd1) begin
                k_set <= k_set - 3'd1;
            end else if (k_set == 3'd1 && !lay_hold) begin
                k_set    <= 3'd0;
                k_len_ok <= sl_ok[k_slot] && (k_id == 8'd0 || sl_first[k_slot] == k_id);
                k_len    <= sl_len[k_slot];
            end
            for (se = 0; se < 8; se = se + 1)
                if (!slot_ok[se]) sl_ok[se] <= 1'b0;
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
// Idle device: answering the host's poll for it.
//
// A mouse that is not moving answers NAK, so there is no report to change.  When
// something is waiting to go out, this module puts a report of its own on the device
// stream in place of that NAK, in the same clock.  The report is the "nothing new"
// report of that device: a mouse report with its last real button byte and every other
// field 0, or the keyboard's last real report.  It then runs through hid_hs_rewrite
// like a report from the device, which adds what is waiting; hid_track sees it as a
// device packet and settles the take on the host's ACK as usual.
//
// Three things follow from sending a packet the device knows nothing about:
//
//   ACK      the host's ACK for it is not passed down to the device.
//   toggle   the host's DATA0/DATA1 sequence for that endpoint is now one step ahead
//            of the device's.  From then on the PID of the device's own reports is
//            swapped (DATA0 <-> DATA1) on the way up, and swapped back by the next
//            report made here.  The CRC16 does not cover the PID.
//   resend   if no ACK is seen, nobody here knows whether the host took the report.
//            The same report has to be offered again before anything else, as a device
//            would.  So the next poll is kept from the device (the last byte of the IN
//            token is damaged, the device ignores it) and answered from here.
//
// Behind a high-speed hub (split transactions) the NAK is the hub's answer to a
// complete-split and the host sends no ACK.  The report made in its place counts once
// the host starts the next split transaction on that endpoint (ss_hit); until then the
// toggle is not moved, and if the host asks again with another complete-split it gets
// the same report again, whatever the hub answers that time (NAK or NYET).
//
// Requests that put the endpoint's toggle back to DATA0 on the device (SET_CONFIGURATION,
// SET_INTERFACE, CLEAR_FEATURE to an endpoint) clear the swap; so does a bus reset.
//
// Limits: the device must have had one report ACKed since it was configured (that is
// where the length, the button byte and the toggle come from), and the report must be
// at most 16 bytes long.  Otherwise nothing is made here and added input waits for the
// device's next own report.
// -------------------------------------------------------------------------------------
module hid_idle (
    input  wire         clk,
    input  wire         rst,
    input  wire         en,             // high-speed relay running
    input  wire         clear,          // device gone or being reset

    input  wire         h_sop,          // host side PHY
    input  wire         h_valid,
    input  wire [7:0]   h_data,
    input  wire         d_sop,          // device side PHY
    input  wire         d_valid,
    input  wire [7:0]   d_data,
    input  wire         d_eop,
    input  wire         d_err,

    // hid_track
    input  wire [1:0]   arm_kind,       // the next device packet answers a poll of this endpoint
    input  wire         go,             //   and is to be changed
    input  wire [5:0]   go_len,
    input  wire [1:0]   tk_hit,         // this byte ends an IN token to this endpoint
    input  wire [1:0]   ackd,           // strobe: a changed report of this kind was ACKed
    input  wire [1:0]   ep_have,        // {mouse, keyboard} endpoint known and configured
    input  wire [2:0]   m_slot,         // endpoint-table entry of that mouse / keyboard
    input  wire [2:0]   k_slot,
    input  wire [2:0]   arm_slot,       // entry the last IN token was for, of any kind
    input  wire         arm_slot_v,
    input  wire [7:0]   slot_ok,
    input  wire         arm_csp,        // that IN token came after a complete-split
    input  wire [1:0]   ss_hit,         // this byte ends a start-split's IN token to this endpoint
    input  wire         sp_good,        // strobe: the device's report that just passed counts as ACKed
    input  wire         settle,         // another entry was chosen and its layout is on its way

    input  wire [7:0]   m_id,
    input  wire [7:0]   k_id,
    input  wire [5:0]   m_btn_off,
    input  wire [4:0]   m_btn_n,
    input  wire [191:0] ep_table,
    input  wire         add_moving,
    input  wire [4:0]   btn_set,
    input  wire [4:0]   btn_clr,
    input  wire [47:0]  key_add,
    input  wire [31:0]  key_blk,

    output wire         s_sop,          // device stream with made reports and swapped PIDs
    output wire         s_valid,
    output wire [7:0]   s_data,
    output wire         s_eop,
    output wire         s_err,
    output wire         s_made,         // with s_sop: this packet is made here
    output wire         h_sop_o,        // host stream as the device is to see it
    output wire [7:0]   h_data_o,
    output reg          m_dirty,        // a button change has not reached the host yet
    output reg          k_dirty         // a key change has not reached the host yet
);
    localparam [7:0] PID_NAK = 8'h5A, PID_DATA0 = 8'hC3, PID_DATA1 = 8'h4B, PID_ACK = 8'hD2,
                     PID_SETUP = 8'h2D, PID_NYET = 8'h96, PID_MDATA = 8'h0F;
    localparam [1:0] K_KBD = 2'd1, K_MOUSE = 2'd2;

    function [15:0] crc16_byte;
        input [15:0] c;
        input [7:0]  d;
        integer n;
        reg [15:0] x;
        begin
            x = c;
            for (n = 0; n < 8; n = n + 1)
                x = (x[0] ^ d[n]) ? ((x >> 1) ^ 16'hA001) : (x >> 1);
            crc16_byte = x;
        end
    endfunction

    wire d_is_data = d_data == PID_DATA0 || d_data == PID_DATA1;

    // ---- the device's last ACKed report, per kind
    reg [127:0] base_m, base_k, sh;
    reg [4:0]   blen_m, blen_k;         // payload bytes, 1..16
    reg         bok_m, bok_k;
    reg         next_m, next_k;         // the device's next PID is DATA1
    // Host and device toggles differ: one bit per endpoint-table entry, because it
    // stays true for an endpoint after another one has been chosen.
    reg  [7:0]  flip;
    wire        flip_m = flip[m_slot];
    wire        flip_k = flip[k_slot];
    reg  [2:0]  s_slot, m_slot_q, k_slot_q;
    // Every entry's last report, so that an endpoint chosen later can be answered for
    // at once: 16 bytes each in a memory, with length, next PID and "ACKed" beside it.
    reg  [7:0]  rmem [0:127];
    reg  [7:0]  rmem_q;
    reg  [7:0]  rok, rnx;
    reg  [4:0]  rlen [0:7];
    reg  [2:0]  r_slot;
    reg         r_any;
    // copying one of them into base_m / base_k after a change of endpoint
    reg         ld_pm, ld_pk, ld_on, ld_k, ld_v;
    reg  [2:0]  ld_slot;
    reg  [4:0]  ld_i;
    reg  [3:0]  ld_iq;
    reg  [7:0]  ld_b0;
    reg         r_fly, r_pid1;
    reg [1:0]   r_kind, r_wait;
    reg [4:0]   r_cnt;

    // ---- the report being made
    reg         syn, mask, was_resend, redo;
    reg [3:0]   mask_t;
    reg [1:0]   s_kind, swait;
    reg [5:0]   s_idx, s_len;
    reg [15:0]  s_crc;
    reg         resend_m, resend_k;
    reg         self_pend, selfgo;
    reg [1:0]   self_kind;
    reg [2:0]   self_cnt;

    wire        want_m = add_moving || m_dirty;
    // Whether the next NAK is to be replaced is worked out a clock ahead: the device
    // answers many clocks after the token that set arm_kind, and this keeps the logic
    // in front of the byte path short.
    reg         trig_ok, trig_ny;
    reg         s_sp;                   // the report being made answers a complete-split
    reg [1:0]   sp_mk;                  // {mouse, keyboard}: made in this split transaction
    reg         m_new, k_new;           // a change that is in no report yet
    reg [2:0]   sp_slot_m, sp_slot_k;
    always @(posedge clk) begin
        trig_ok <= en && go && !syn &&
                   ((arm_kind == K_MOUSE && want_m  && bok_m && !resend_m && go_len == {1'b0, blen_m}) ||
                    (arm_kind == K_KBD   && k_dirty && bok_k && !resend_k && go_len == {1'b0, blen_k}));
        trig_ny <= arm_csp && ((arm_kind == K_MOUSE && sp_mk[1]) || (arm_kind == K_KBD && sp_mk[0]));
    end
    wire        trig_a = d_sop && !mask && !syn && trig_ok &&
                         (d_data == PID_NAK || (trig_ny && d_data == PID_NYET));
    wire        start  = trig_a || selfgo;
    wire [1:0]  start_kind = selfgo ? self_kind : arm_kind;
    wire        start_pid1 = (start_kind == K_MOUSE) ? next_m ^ flip_m : next_k ^ flip_k;

    wire        r_ok      = h_sop ? h_data == PID_ACK : 1'b1;
    wire        real_sop  = d_sop && !mask && !syn && !selfgo;
    wire        swap_real = real_sop && d_is_data &&
                            arm_slot_v && flip[arm_slot];

    wire [3:0]  bi       = s_idx[3:0];
    // the mouse's "nothing new" report, kept ready: report ID, button bytes as last
    // seen, everything else 0
    reg [127:0] made_m;
    integer     mi;
    always @(posedge clk)
        for (mi = 0; mi < 16; mi = mi + 1)
            made_m[8*mi +: 8] <= (mi == 0 && m_id != 8'd0) ? m_id :
                                 (m_btn_n != 5'd0 && (mi == m_btn_off ||
                                                      (m_btn_n > 5'd8 && mi == m_btn_off + 6'd1)))
                                     ? base_m[8*mi +: 8] : 8'd0;
    wire [7:0]  pay_byte = (s_kind == K_MOUSE) ? made_m[8*bi +: 8] : base_k[8*bi +: 8];
    wire [7:0]  syn_byte = (s_idx <  s_len)        ? pay_byte :
                           (s_idx == s_len)        ? ~s_crc[7:0] : ~s_crc[15:8];

    assign s_sop   = real_sop || selfgo;
    assign s_made  = start;
    assign s_valid = syn ? (s_idx < s_len + 6'd2) : (d_valid && !mask);
    assign s_eop   = syn ? (s_idx == s_len + 6'd2) : (d_eop && !mask);
    assign s_err   = !syn && d_err && !mask;
    assign s_data  = start     ? (start_pid1 ? PID_DATA1 : PID_DATA0) :
                     syn       ? syn_byte :
                     swap_real ? (d_data == PID_DATA0 ? PID_DATA1 : PID_DATA0) : d_data;

    // host -> device: the ACK of a made report stops here; a poll that has to be
    // answered from here is damaged in its last byte
    wire kill = en && ((tk_hit == K_MOUSE && resend_m) || (tk_hit == K_KBD && resend_k));
    assign h_sop_o  = h_sop && !(en && swait != 2'd0 && h_data == PID_ACK);
    assign h_data_o = kill ? h_data ^ 8'hF8 : h_data;

    // ---- requests that reset the device's toggle
    reg [1:0]  su, su_n;
    reg [7:0]  su_b0;
    reg [6:0]  su_addr;                 // the device the SETUP is addressed to
    reg [7:0]  su_m;                    // its endpoint-table entries
    integer    sm;
    always @(posedge clk)
        for (sm = 0; sm < 8; sm = sm + 1)
            su_m[sm] <= ep_table[24*sm + 13 +: 7] == su_addr;
    wire       su_hit = h_valid && su == 2'd2 && su_n == 2'd1 &&
                        ((su_b0 == 8'h02 && h_data == 8'h01) ||     // CLEAR_FEATURE, endpoint
                         (su_b0 == 8'h00 && h_data == 8'h09) ||     // SET_CONFIGURATION
                         (su_b0 == 8'h01 && h_data == 8'h0B));      // SET_INTERFACE

    integer    fi;
    reg [4:0]  btn_set_q, btn_clr_q;
    reg [47:0] key_add_q;
    reg [31:0] key_blk_q;

    always @(posedge clk) begin
        selfgo <= 1'b0;

        if (rst || !en) begin
            // The host being one report ahead of the device is still true after a
            // suspend and resume: flip is kept through those.
            bok_m <= 1'b0;  bok_k <= 1'b0;
            if (rst || clear) flip <= 8'd0;
            next_m <= 1'b0;  next_k <= 1'b0;
            r_fly <= 1'b0;  r_wait <= 2'd0;
            syn <= 1'b0;  mask <= 1'b0;  swait <= 2'd0;  was_resend <= 1'b0;  redo <= 1'b0;
            resend_m <= 1'b0;  resend_k <= 1'b0;  self_pend <= 1'b0;
            su <= 2'd0;
            rok <= 8'd0;  r_any <= 1'b0;
            ld_pm <= 1'b0;  ld_pk <= 1'b0;  ld_on <= 1'b0;  ld_v <= 1'b0;
            m_dirty <= 1'b0;  k_dirty <= 1'b0;  m_new <= 1'b0;  k_new <= 1'b0;
            sp_mk <= 2'd0;
            btn_set_q <= 5'd0;  btn_clr_q <= 5'd0;  key_add_q <= 48'd0;  key_blk_q <= 32'd0;
        end else begin
            // ---- the device's own reports: keep the last one the host ACKed
            if (real_sop) begin
                r_fly  <= arm_slot_v && d_is_data;
                r_kind <= arm_kind;
                r_slot <= arm_slot;
                r_pid1 <= d_data == PID_DATA1;
                r_cnt  <= 5'd0;
                r_wait <= 2'd0;
                r_any  <= 1'b0;
                if (arm_slot_v && d_is_data) rok[arm_slot] <= 1'b0;
            end
            if (d_valid && !mask && r_fly) begin
                if (r_cnt < 5'd16) sh[8*r_cnt[3:0] +: 8] <= d_data;
                if (r_cnt != 5'd31) r_cnt <= r_cnt + 5'd1;
            end
            if (d_eop && !mask && r_fly) begin
                r_fly <= 1'b0;
                if (!d_err && r_cnt >= 5'd3) begin
                    r_wait <= r_kind;
                    r_any  <= 1'b1;
                end
            end

            // ---- after a change of endpoint: its last report out of the memory
            ld_v  <= 1'b0;
            ld_iq <= ld_i[3:0];
            if (ld_v) begin
                if (ld_k) base_k[8*ld_iq +: 8] <= rmem_q;
                else      base_m[8*ld_iq +: 8] <= rmem_q;
                if (ld_iq == 4'd0) ld_b0 <= rmem_q;
            end
            if (ld_on) begin
                if (!rok[ld_slot] || ld_slot != (ld_k ? k_slot : m_slot)) begin
                    ld_on <= 1'b0;                      // gone, or a new report is coming in
                end else if (!ld_i[4]) begin
                    ld_v <= 1'b1;
                    ld_i <= ld_i + 5'd1;
                end else if (!ld_v) begin
                    ld_on <= 1'b0;
                    if (ld_k) begin
                        if (k_id == 8'd0 || ld_b0 == k_id) begin
                            blen_k <= rlen[ld_slot];  next_k <= rnx[ld_slot];  bok_k <= 1'b1;
                        end
                    end else if (m_id == 8'd0 || ld_b0 == m_id) begin
                        blen_m <= rlen[ld_slot];  next_m <= rnx[ld_slot];  bok_m <= 1'b1;
                    end
                end
            end else if ((ld_pm || ld_pk) && !settle) begin     // m_id is the new entry's
                ld_on   <= 1'b1;
                ld_k    <= !ld_pm;
                ld_slot <= ld_pm ? m_slot : k_slot;
                ld_i    <= 5'd0;
                if (ld_pm) ld_pm <= 1'b0; else ld_pk <= 1'b0;
            end

            // ---- the report being made
            if (start) begin
                syn    <= 1'b1;
                s_kind <= start_kind;
                s_slot <= (start_kind == K_MOUSE) ? m_slot : k_slot;
                s_idx  <= 6'd0;
                s_len  <= (start_kind == K_MOUSE) ? {1'b0, blen_m} : {1'b0, blen_k};
                s_crc  <= 16'hFFFF;
                was_resend <= selfgo;
                s_sp   <= trig_a && arm_csp;
                if (trig_a) begin
                    mask   <= 1'b1;             // the rest of the device's NAK
                    mask_t <= 4'd15;
                end
            end else if (syn) begin
                s_idx <= s_idx + 6'd1;
                if (s_idx < s_len) s_crc <= crc16_byte(s_crc, pay_byte);
                if (s_idx == s_len + 6'd2) begin
                    syn   <= 1'b0;
                    if (!s_sp) begin
                        swait <= s_kind;
                    end else if (s_kind == K_MOUSE) begin
                        sp_mk[1]  <= 1'b1;
                        sp_slot_m <= s_slot;
                    end else begin
                        sp_mk[0]  <= 1'b1;
                        sp_slot_k <= s_slot;
                    end
                end
            end
            if (mask && !start) begin
                mask_t <= mask_t - 4'd1;
                if (d_eop || mask_t == 4'd0) mask <= 1'b0;
            end

            // ---- a poll answered from here: start a few clocks after the token
            if (kill) begin
                self_pend <= 1'b1;
                self_kind <= tk_hit;
                self_cnt  <= 3'd4;
            end else if (self_pend) begin
                self_cnt <= self_cnt - 3'd1;
                if (self_cnt == 3'd0) begin
                    self_pend <= 1'b0;
                    selfgo    <= 1'b1;
                end
            end

            // ---- host side
            if (h_sop || sp_good) begin
                r_wait <= 2'd0;
                r_any  <= 1'b0;
                if (r_any && r_ok) begin
                    rok[r_slot]  <= r_cnt <= 5'd18;
                    rlen[r_slot] <= r_cnt - 5'd2;
                    rnx[r_slot]  <= !r_pid1;
                end
                if (r_wait != 2'd0 && r_ok) begin
                    if (r_wait == K_MOUSE) begin
                        next_m <= !r_pid1;
                        if (m_id == 8'd0 || sh[7:0] == m_id) begin
                            base_m <= sh;  blen_m <= r_cnt - 5'd2;  bok_m <= r_cnt <= 5'd18;
                        end
                    end else begin
                        next_k <= !r_pid1;
                        if (k_id == 8'd0 || sh[7:0] == k_id) begin
                            base_k <= sh;  blen_k <= r_cnt - 5'd2;  bok_k <= r_cnt <= 5'd18;
                        end
                    end
                end
            end
            if (h_sop) begin
                swait  <= 2'd0;
                if (swait != 2'd0) begin
                    if (h_data == PID_ACK) begin
                        flip[s_slot] <= !flip[s_slot];
                        if (swait == K_MOUSE) resend_m <= 1'b0; else resend_k <= 1'b0;
                        // a report that was offered twice may have been dropped by the
                        // host as a repeat: what it carried besides the take goes again
                        redo <= was_resend;
                    end else begin
                        if (swait == K_MOUSE) resend_m <= 1'b1; else resend_k <= 1'b1;
                    end
                end

                su <= (h_data == PID_SETUP) ? 2'd1 :
                      (su == 2'd1 && h_data == PID_DATA0) ? 2'd2 : 2'd0;
                su_n <= 2'd0;
            end else if (h_valid && su == 2'd1 && su_n == 2'd0) begin
                su_addr <= h_data[6:0];     // first byte after the SETUP PID is the address
                su_n    <= 2'd1;
            end else if (h_valid && su == 2'd2) begin
                if (su_n == 2'd0) su_b0 <= h_data;
                if (su_n != 2'd3) su_n <= su_n + 2'd1;
            end

            // ---- changes still to reach the host
            // A change that comes after the report that is being counted had started
            // is not in it (behind a hub the count comes a whole poll later): m_new /
            // k_new keep it waiting.
            if (ackd != 2'd0) begin
                if (ackd == K_MOUSE) m_dirty <= redo || m_new; else k_dirty <= redo || k_new;
                if (redo) begin m_dirty <= 1'b1;  k_dirty <= 1'b1; end
                redo <= 1'b0;
            end
            if (go && ((start && start_kind == K_MOUSE) || (real_sop && d_is_data && arm_kind == K_MOUSE)))
                m_new <= 1'b0;
            if (go && ((start && start_kind == K_KBD) || (real_sop && d_is_data && arm_kind == K_KBD)))
                k_new <= 1'b0;
            if (selfgo) begin
                if (self_kind == K_MOUSE) m_new <= 1'b0; else k_new <= 1'b0;
            end
            btn_set_q <= btn_set;  btn_clr_q <= btn_clr;
            key_add_q <= key_add;  key_blk_q <= key_blk;
            if (btn_set != btn_set_q || btn_clr != btn_clr_q) begin m_dirty <= 1'b1;  m_new <= 1'b1; end
            if (key_add != key_add_q || key_blk != key_blk_q) begin k_dirty <= 1'b1;  k_new <= 1'b1; end

            // ---- split: a report made here counts once the host starts the next
            // split transaction on that endpoint (or the endpoint is no longer chosen)
            if (sp_mk[1] && (ss_hit == K_MOUSE || m_slot != m_slot_q)) begin
                flip[sp_slot_m] <= !flip[sp_slot_m];
                sp_mk[1] <= 1'b0;
            end
            if (sp_mk[0] && (ss_hit == K_KBD || k_slot != k_slot_q)) begin
                flip[sp_slot_k] <= !flip[sp_slot_k];
                sp_mk[0] <= 1'b0;
            end

            // ---- toggle reset on the device
            // also when another endpoint is chosen: the stored report, its length and
            // the device's next PID belong to the old one, and the new one's are fetched
            m_slot_q <= m_slot;
            k_slot_q <= k_slot;
            if ((su_hit && su_m[m_slot]) || !ep_have[1] || m_slot != m_slot_q) begin
                bok_m <= 1'b0;  resend_m <= 1'b0;
                ld_pm <= !(su_hit && su_m[m_slot]) && ep_have[1];
                if (ld_on && !ld_k) ld_on <= 1'b0;
            end
            if ((su_hit && su_m[k_slot]) || !ep_have[0] || k_slot != k_slot_q) begin
                bok_k <= 1'b0;  resend_k <= 1'b0;
                ld_pk <= !(su_hit && su_m[k_slot]) && ep_have[0];
                if (ld_on && ld_k) ld_on <= 1'b0;
            end
            if (su_hit) begin
                self_pend <= 1'b0;  swait <= 2'd0;
            end
            if (su_hit && su_m[sp_slot_m]) sp_mk[1] <= 1'b0;
            if (su_hit && su_m[sp_slot_k]) sp_mk[0] <= 1'b0;
            for (fi = 0; fi < 8; fi = fi + 1)
                if (!slot_ok[fi] || (su_hit && su_m[fi])) begin
                    flip[fi] <= 1'b0;
                    rok[fi]  <= 1'b0;
                end

            // a report that came from the hub in two pieces (MDATA then DATA): the
            // stored "nothing new" report and the next PID belong to the whole report,
            // which this is not.  Make nothing for that endpoint until one whole report
            // has been counted again (which rewrites next, base, blen and bok together).
            if (real_sop && arm_slot_v && arm_csp && d_data == PID_MDATA) begin
                rok[arm_slot] <= 1'b0;
                if (arm_kind == K_MOUSE) bok_m <= 1'b0;
                if (arm_kind == K_KBD)   bok_k <= 1'b0;
            end
        end
    end

    // the memory: written as a report goes by, read one byte a clock when copying
    always @(posedge clk) begin
        if (en && d_valid && !mask && r_fly && r_cnt < 5'd16)
            rmem[{r_slot, r_cnt[3:0]}] <= d_data;
        rmem_q <= rmem[{ld_slot, ld_i[3:0]}];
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
    wire        add_moving, m_want, k_want, mv_ready, key_ready, take_held_o;
    wire        m_start, m_ack, m_lost, m_hold, go, live;
    wire        s_sop, s_valid, s_eop, s_err, m_dirty, k_dirty;
    wire [7:0]  s_data;
    wire [1:0]  arm_kind, tk_hit, ackd, ep_have;
    wire [2:0]  m_slot, k_slot, arm_slot;
    wire        arm_slot_v;
    wire [7:0]  slot_ok;
    wire [1:0]  go_kind;
    wire [5:0]  go_len;
    wire [15:0] n_changed;
    wire [7:0]  n_lost;
    wire        lay_hold, lay_pend, settle;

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
        .add_moving(add_moving),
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

    // One register between making a report and changing it: the tracker and the rewrite
    // both work on this registered stream.
    reg        q_sop, q_valid, q_eop, q_err, q_made;
    reg  [7:0] q_data;
    wire       arm_csp, sp_good, ev_add;
    wire [1:0] ss_hit;
    always @(posedge clk) begin
        q_data <= s_data;
        q_made <= s_made;
        if (rst) {q_sop, q_valid, q_eop, q_err} <= 4'd0;
        else     {q_sop, q_valid, q_eop, q_err} <= {s_sop, s_valid, s_eop, s_err};
    end

    hid_track u_track (
        .clk(clk), .rst(rst), .en(hs_en),
        .h_sop(h_sop), .h_valid(h_valid), .h_data(h_data),
        .d_sop(q_sop), .d_valid(q_valid), .d_data(q_data), .d_eop(q_eop), .d_err(q_err),
        .ep_table(ep_table), .sel_m(sel_m), .sel_k(sel_k), .m_id(m_id), .k_id(k_id),
        // a take kept after a lost ACK has to go into the repeat, whatever else waits
        .m_want(m_want || m_dirty || take_held_o), .k_want(k_want || k_dirty), .rw_live(live),
        .d_made(q_made), .rpt_end(rpt_end), .rpt_ok(rpt_ok), .rpt_slot(rpt_slot),
        .lay_pend(lay_pend), .lay_hold(lay_hold), .settle(settle),
        .arm_csp(arm_csp), .ss_hit(ss_hit), .sp_good(sp_good), .ev_add(ev_add),
        .arm_kind(arm_kind), .tk_hit(tk_hit), .ackd(ackd), .ep_have(ep_have),
        .m_slot(m_slot), .k_slot(k_slot), .arm_slot(arm_slot), .arm_slot_v(arm_slot_v), .slot_ok(slot_ok),
        .ev_start(ev_start), .ev_byte(ev_byte), .ev_commit(ev_commit), .ev_mod(ev_mod),
        .go(go), .go_kind(go_kind), .go_len(go_len),
        .m_start(m_start), .m_ack(m_ack), .m_lost(m_lost), .m_hold(m_hold),
        .n_changed(n_changed), .n_lost(n_lost)
    );

    hid_idle u_idle (
        .clk(clk), .rst(rst), .en(hs_en), .clear(clear),
        .h_sop(h_sop), .h_valid(h_valid), .h_data(h_data),
        .d_sop(d_sop), .d_valid(d_valid), .d_data(d_data), .d_eop(d_eop), .d_err(d_err),
        .arm_kind(arm_kind), .go(go), .go_len(go_len), .tk_hit(tk_hit), .ackd(ackd),
        .ep_have(ep_have),
        .m_slot(m_slot), .k_slot(k_slot), .arm_slot(arm_slot), .arm_slot_v(arm_slot_v), .slot_ok(slot_ok),
        .arm_csp(arm_csp), .ss_hit(ss_hit), .sp_good(sp_good), .settle(settle),
        .m_id(m_id), .k_id(k_id), .ep_table(ep_table),
        .m_btn_off(m_btn_off), .m_btn_n(m_btn_n),
        .add_moving(add_moving), .btn_set(btn_set), .btn_clr(btn_clr),
        .key_add(key_add), .key_blk(key_blk),
        .s_sop(s_sop), .s_valid(s_valid), .s_data(s_data), .s_eop(s_eop), .s_err(s_err),
        .s_made(s_made),
        .h_sop_o(h_sop_o), .h_data_o(h_data_o),
        .m_dirty(m_dirty), .k_dirty(k_dirty)
    );

    // for the report stream
    wire ev_start, ev_byte, ev_commit, ev_mod, s_made;
    reg  made_cur;
    always @(posedge clk) begin
        if (s_sop) made_cur <= s_made;
        if (rst) x_ev <= 53'd0;
        else     x_ev <= {btn_set, ev_add ? take_wh[7:0] : 8'd0, ev_add ? take_y : 16'd0,
                          ev_add ? take_x : 16'd0, made_cur, ev_mod, ev_commit, arm_slot,
                          ev_byte, ev_start};
    end

    assign d_sop_o   = q_sop;
    assign d_valid_o = q_valid;
    assign d_eop_o   = q_eop;
    assign d_err_o   = q_err;

    hid_hs_rewrite u_rw (
        .clk(clk), .rst(rst),
        .s_sop(q_sop), .s_valid(q_valid), .s_data(q_data),
        .go(go), .go_kind(go_kind), .go_len(go_len),
        .m_id(m_id), .m_btn_off(m_btn_off), .m_btn_n(m_btn_n), .m_x_off(m_x_off), .m_x_w(m_x_w),
        .m_y_off(m_y_off), .m_y_w(m_y_w), .m_wh_off(m_wh_off), .m_wh_w(m_wh_w),
        .m_pan_ok(m_pan_ok), .m_pan_off(m_pan_off),
        .k_id(k_id), .k_mod_ok(k_mod_ok), .k_mod_off(k_mod_off), .k_keys_off(k_keys_off),
        .k_n_keys(k_n_keys), .k_bm_off(k_bm_off), .k_bm_first(k_bm_first), .k_bm_n(k_bm_n),
        .take_x(take_x), .take_y(take_y), .take_wh(take_wh), .take_pan(take_pan),
        .btn_set(btn_set), .btn_clr(btn_clr), .axis_block(axis_block),
        .key_add(key_add), .key_blk(key_blk),
        .o_data(d_data_o), .live(live)
    );
endmodule

`default_nettype wire
