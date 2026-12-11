// hid_desc.v  -  where the mouse and keyboard fields sit, read from the HID report
//                descriptor
//
// STATUS: simulated on its own (sim/test_hid_desc.py).  Never run on hardware.
//
// usb_parser follows GET_DESCRIPTOR(HID report) as the device's answer streams past and
// hands the descriptor bytes to hid_desc_fields.  This module walks the items and works
// out, for the mouse report, where the buttons, X, Y and the wheel are, and for the
// keyboard report, where the modifier byte, the key array and the key bitmap are.
// hid_map (hid_add_input.v) takes the result in place of the boot layout.
//
//   rd_start    a new report descriptor begins: forget everything
//   rd_byte     next descriptor byte in rd_data
//   rd_commit   the data packet those bytes came in was good: keep them
//   rd_undo     it was bad (CRC, wrong toggle): the host asks again, so go back to the
//               state at the last rd_commit
//
// Horizontal scroll: the AC Pan usage (Consumer page 0x0C, usage 0x238), when it is an
// 8-bit field on a byte in the report that has X and Y (desc_m_pan_ok, desc_m_pan_off).
//
// What is followed:
//   global items   Usage Page, Report Size, Report Count, Report ID
//   local items    Usage, Usage Minimum, Usage Maximum (also the 4-byte form that carries
//                  its own page)
//   main items     Input, Collection, End Collection.  Output and Feature only clear the
//                  local items, they take no room in the input report.
//
// Fields are only taken inside an application collection whose usage is Generic Desktop
// Mouse (1:2) or Pointer (1:1), so the X and Y of a joystick or tablet are not mistaken
// for a mouse.  With report IDs, the fields come from the first report that has both X
// and Y; offsets then count the ID byte as byte 0, as hid_map expects.
//
// desc_valid pulses at each rd_commit once X and Y are known, so a wheel that arrives in
// a later packet of the descriptor updates the result.
//
// Keyboard.  Inside an application collection whose usage is Generic Desktop Keyboard
// (1:6) or Keypad (1:7), Input items with a usage range on the keyboard page (7) are:
//   modifiers   8 one-bit fields, usages 0xE0..0xE7
//   key array   8-bit array fields: each byte holds the usage of one pressed key
//               (6 of them in the boot layout)
//   key bitmap  one-bit fields, one per usage from Usage Minimum up: an "NKRO" keyboard
// A keyboard can have the array, the bitmap, or both in one report.  With report IDs the
// fields come from the first report that has an array or a bitmap.  desc_k_valid pulses
// like desc_valid.  A field that does not start on a byte comes as "not present".
//
// What hid_map can take is byte-aligned fields of 8 or 16 bits, and one shape that is
// not: 12-bit X and Y packed into three bytes, X starting on a byte and Y four bits into
// the next one.  That comes as width 12 for both, with Y's offset the byte it starts
// in.  Anything else (10-bit fields, 12-bit fields in another arrangement) is reported
// with width 0, "field not present", and desc_m_unsup is set: X and Y of a report that
// is not understood are left alone.  Buttons, wheel and horizontal scroll are still given
// when they are whole bytes; their positions do not depend on what X and Y look like.
//
// A report can be described in pieces, its Report ID coming back after another report
// (ID 1, ID 2, ID 1 again).  The second piece goes on where the first one stopped, and
// the same Report ID given twice in a row changes nothing.  The position of one earlier
// report is remembered.  It is kept while the reports in between have no Input fields
// (Feature reports, the usual case); if one of them has, that one is remembered instead
// and the first report's second piece is placed wrongly.
//
// Not handled: Push / Pop, more than 8 usages before the X / Y / wheel usage of one
// Input item, reports longer than 64 bytes, a keyboard that splits its keys over
// two reports (only the first is used), AC Pan that is 16 bits wide, not on a byte, given
// as part of a usage range, or in another report than X and Y.
//
// One descriptor is read at a time and the outputs are what the last one held.  Keeping
// them per interface is usb_sniffer's job (usb_parser.v): it stores each result under
// the endpoint-table entry of the interface the descriptor was asked for.

`default_nettype none

module hid_desc_fields #(
    parameter MEDIA = 1                 // 0 = do not parse consumer (media key) reports
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear,           // device gone

    input  wire        rd_start,
    input  wire        rd_byte,
    input  wire [7:0]  rd_data,
    input  wire        rd_commit,
    input  wire        rd_undo,

    output reg         desc_valid,      // strobe: the fields below are for a mouse report
    output reg         desc_known,      // level: they have been set since the device arrived
    output reg         desc_m_unsup,    // X/Y found, but not 8 or 16 bits on a byte nor the packed 12-bit pair
    output reg  [7:0]  desc_m_id,       // report ID, 0 = reports have no ID byte
    output reg  [5:0]  desc_m_btn_off,
    output reg  [4:0]  desc_m_btn_n,    // buttons, one bit each from bit 0; 0 = none usable
    output reg  [5:0]  desc_m_x_off,
    output reg  [4:0]  desc_m_x_w,      // 8, 16, 12 (packed pair), 0 = not present / not supported
    output reg  [5:0]  desc_m_y_off,
    output reg  [4:0]  desc_m_y_w,
    output reg  [5:0]  desc_m_wh_off,
    output reg  [4:0]  desc_m_wh_w,
    output reg         desc_m_pan_ok,   // there is an 8-bit AC Pan field (horizontal scroll)
    output reg  [5:0]  desc_m_pan_off,

    output reg         desc_k_valid,    // strobe: the fields below are for a keyboard report
    output reg         desc_k_known,    // level
    output reg  [7:0]  desc_k_id,       // report ID, 0 = none
    output reg         desc_k_mod_ok,   // there is a modifier byte
    output reg  [5:0]  desc_k_mod_off,
    output reg  [5:0]  desc_k_keys_off, // key array
    output reg  [3:0]  desc_k_n_keys,   //   bytes in it, 0 = none
    output reg  [5:0]  desc_k_bm_off,   // key bitmap: byte it starts in
    output reg  [7:0]  desc_k_bm_first, //   usage of its bit 0
    output reg  [7:0]  desc_k_bm_n,     //   bits in it, 0 = none

    output reg         desc_c_valid,    // strobe: the fields below are for a consumer (media) report
    output reg         desc_c_known,    // level: set since the device arrived, last consumer report wins
    output reg  [7:0]  desc_c_id,       // report ID, 0 = none
    output reg  [3:0]  desc_c_off,      // byte the usage array starts in
    output reg         desc_c_16,       // its elements are 16 bits (else 8)
    output reg  [4:0]  desc_c_len       // report length in bytes, 0 = over 16 (unusable)
);
    // ---------------------------------------------------------------- state
    // item walker
    reg  [2:0]  left;                   // data bytes of the current item still to come
    reg  [7:0]  pfx;                    // its prefix byte
    reg  [1:0]  nb;                     // data bytes taken so far
    reg  [23:0] val;                    // those bytes (the last one is used as it arrives)
    reg         lng;                    // long item: next byte is its data size
    reg  [8:0]  skip;                   // long item: bytes to skip
    // global items
    reg  [15:0] page;
    reg  [7:0]  rsize;
    reg  [7:0]  rcount;
    reg  [7:0]  rid;
    // position in the input report
    reg  [9:0]  bitpos;
    reg         ovf;                    // past 1023 bits: positions no longer known
    // local items since the last main item
    reg  [3:0]  ucnt;                   // usages so far (stops at 8)
    reg  [15:0] umin, uminp;            // Usage Minimum and its page
    reg         umin_short;             // it was a short-form item: its page joins at the main item
    reg         x_s, y_s, wh_s, btn_s;  // X / Y / wheel usage seen, a button-page usage seen
    reg         x_short, y_short, wh_short, btn_short;  // that hit came from a short-form usage
    reg  [2:0]  x_i, y_i, wh_i;         // which usage of the item it was
    reg         u1_set;                 // first usage, for Collection
    reg  [15:0] u1, u1p;
    reg         u1_short;
    // collections
    reg  [3:0]  depth;
    reg         in_mouse;
    // what was found in the current report
    reg         locked;                 // a report with X and Y is complete: ignore the rest
    reg         c_btn, c_x, c_y, c_wh;
    reg  [9:0]  c_btn_bit, c_x_bit, c_y_bit, c_wh_bit;
    reg  [4:0]  c_btn_n;
    reg  [7:0]  c_x_w, c_y_w, c_wh_w;
    reg  [7:0]  c_id;
    // keyboard
    reg         rng_s;                  // a Usage Minimum seen since the last main item
    reg         in_kbd;
    reg         k_locked;
    reg         c_kmod, c_karr, c_kbm;
    reg  [9:0]  c_kmod_bit, c_karr_bit, c_kbm_bit;
    reg  [3:0]  c_karr_n;
    reg  [7:0]  c_kbm_first, c_kbm_n;
    reg  [7:0]  c_kid;
    // horizontal scroll
    reg         pan_s;                  // the AC Pan usage seen since the last main item
    reg         pan_short;              // that hit came from a short-form usage
    reg  [2:0]  pan_i;                  // which usage of the item it was
    reg         c_pan;
    reg  [5:0]  c_pan_off;
    // consumer (media key) carrier: a usage array on the Consumer page
    reg         in_cons;                // inside a Consumer Control application collection
    reg         lmin_le1;               // Logical Minimum is 0 or 1
    reg         lmin0;                  //   its low bit
    reg         c_carr;                 // a usable consumer usage-array field was found
    reg         c_cdone;                // its report length is known (a later Report ID closed it)
    reg  [3:0]  c_coff;                 // byte the array starts in
    reg         c_c16;                  // 16-bit elements
    reg  [7:0]  c_cid;                  // its report ID
    reg  [4:0]  c_clen;                 // report length in bytes
    // a report whose ID comes back: where the report with X and Y, or else the one
    // left last, had got to
    reg         had_id;                 // a Report ID item has been seen
    reg         sv_ok;
    reg  [7:0]  sv_rid;
    reg  [9:0]  sv_bitpos;
    reg         sv_ovf;

    localparam integer SW = 3+8+2+24+1+9 + 16+8+8+8 + 10+1 + 4+16+16+4+9+1+16+16 + 4+1
                            + 1+4+40+5+24+8 + 1+1+1+3+30+4+16+8 + 1+3+1+6 + 1+1+8+10+1
                            + 1+1+1+1+1+1+1
                            + 1+1+1+1+1+4+1+8+5;
    reg  [SW-1:0] sv;                   // copy at the last rd_commit

    `define HID_DESC_STATE {left, pfx, nb, val, lng, skip,  page, rsize, rcount, rid, \
                            bitpos, ovf,  ucnt, umin, uminp, x_s, y_s, wh_s, btn_s, \
                            x_i, y_i, wh_i, u1_set, u1, u1p,  depth, in_mouse, \
                            locked, c_btn, c_x, c_y, c_wh, c_btn_bit, c_x_bit, c_y_bit, \
                            c_wh_bit, c_btn_n, c_x_w, c_y_w, c_wh_w, c_id, \
                            rng_s, in_kbd, k_locked, c_kmod, c_karr, c_kbm, c_kmod_bit, \
                            c_karr_bit, c_kbm_bit, c_karr_n, c_kbm_first, c_kbm_n, c_kid, \
                            pan_s, pan_i, c_pan, c_pan_off, \
                            x_short, y_short, wh_short, btn_short, pan_short, u1_short, umin_short, \
                            in_cons, lmin_le1, lmin0, c_carr, c_cdone, c_coff, c_c16, c_cid, c_clen, \
                            had_id, sv_ok, sv_rid, sv_bitpos, sv_ovf}

    // ---------------------------------------------------------------- item decode
    wire        walking  = rd_byte && skip == 9'd0 && !lng;
    wire        at_pfx   = walking && left == 3'd0;
    wire        is_long  = at_pfx && rd_data == 8'hFE;
    wire        item_now = walking && ((left == 3'd0) ? (rd_data[1:0] == 2'd0 && !is_long)
                                                      : (left == 3'd1));
    wire [7:0]  ipfx     = (left == 3'd0) ? rd_data : pfx;
    // value: bytes already held, plus the one arriving now
    wire [31:0] ival     = (left == 3'd0) ? 32'd0 :
                           (nb == 2'd0)   ? {24'd0, rd_data} :
                           (nb == 2'd1)   ? {16'd0, rd_data, val[7:0]} :
                           (nb == 2'd2)   ? {8'd0, rd_data, val[15:0]} :
                                            {rd_data, val[23:0]};
    wire        isz4     = ipfx[1:0] == 2'd3;
    wire [7:0]  ival8    = (|ival[31:8]) ? 8'hFF : ival[7:0];      // sizes and counts
    wire [15:0] upage    = isz4 ? ival[31:16] : page;              // page of a usage item
    wire [15:0] uval     = ival[15:0];
    // a short-form Usage Minimum / first Usage carries no page of its own: the page in
    // force at the item that uses it is the one that counts (HID 1.11 6.2.2.8)
    wire [15:0] umin_pg  = umin_short ? page : uminp;
    wire [15:0] u1_pg    = u1_short   ? page : u1p;

    // Usage Minimum .. Usage Maximum: which usage of the item X, Y and the wheel are
    wire        rng_ok   = uval >= umin;
    wire [15:0] rng_n    = uval - umin + 16'd1;
    wire        rx_in    = rng_ok && umin_pg == 16'd1 && umin <= 16'h30 && uval >= 16'h30;
    wire        ry_in    = rng_ok && umin_pg == 16'd1 && umin <= 16'h31 && uval >= 16'h31;
    wire        rw_in    = rng_ok && umin_pg == 16'd1 && umin <= 16'h38 && uval >= 16'h38;
    wire [15:0] rx_at    = {12'd0, ucnt} + (16'h30 - umin);
    wire [15:0] ry_at    = {12'd0, ucnt} + (16'h31 - umin);
    wire [15:0] rw_at    = {12'd0, ucnt} + (16'h38 - umin);
    wire [16:0] rng_cnt  = {13'd0, ucnt} + {1'b0, rng_n};

    // Input item: where each field is
    wire [10:0] x_bit    = {1'b0, bitpos} + x_i  * rsize;
    wire [10:0] y_bit    = {1'b0, bitpos} + y_i  * rsize;
    wire [10:0] wh_bit   = {1'b0, bitpos} + wh_i * rsize;
    wire [15:0] span     = rsize * rcount;
    wire [16:0] next_pos = {7'd0, bitpos} + {1'b0, span};
    wire        take     = in_mouse && !locked && !ovf && !ival[0] && ival[1];  // Data, Variable
    wire [7:0]  pan_byte = {1'b0, bitpos[9:3]} + {5'd0, pan_i};    // of an item of 8-bit fields
    // keyboard: a Data field with a usage range on the keyboard page
    wire        ktake    = in_kbd && !k_locked && !ovf && !ival[0] && rng_s && umin_pg == 16'd7;

    // ---------------------------------------------------------------- result
    function fits(input [9:0] b, input [7:0] w);    // what hid_map can take
        fits = b[2:0] == 3'd0 && !b[9] && (w == 8'd8 || w == 8'd16);
    endfunction
    // the packed pair: X on a byte (0..31), Y four bits into the byte after it
    wire p12    = c_x_w == 8'd12 && c_y_w == 8'd12 && c_x_bit[2:0] == 3'd0 &&
                  c_x_bit[9:8] == 2'd0 && c_y_bit[2:0] == 3'd4 &&
                  c_y_bit[9:3] == c_x_bit[9:3] + 7'd1;
    wire xy_ok  = (fits(c_x_bit, c_x_w) && fits(c_y_bit, c_y_w)) || p12;
    wire wh_ok  = c_wh && fits(c_wh_bit, c_wh_w);
    wire btn_ok = c_btn && c_btn_bit[2:0] == 3'd0 && !c_btn_bit[9] && c_btn_n != 5'd0;
    function onbyte(input [9:0] b);
        onbyte = b[2:0] == 3'd0 && !b[9];
    endfunction

    always @(posedge clk) begin
        desc_valid   <= 1'b0;
        desc_k_valid <= 1'b0;
        desc_c_valid <= 1'b0;

        if (rd_byte) begin
            if (skip != 9'd0) begin
                skip <= skip - 9'd1;
            end else if (lng) begin
                lng  <= 1'b0;
                skip <= {1'b0, rd_data} + 9'd1;         // its tag byte and its data
            end else if (left == 3'd0) begin
                pfx  <= rd_data;
                nb   <= 2'd0;
                if (rd_data == 8'hFE) lng <= 1'b1;
                else left <= (rd_data[1:0] == 2'd3) ? 3'd4 : {1'b0, rd_data[1:0]};
            end else begin
                left <= left - 3'd1;
                nb   <= nb + 2'd1;
                case (nb)
                    2'd0: val[7:0]   <= rd_data;
                    2'd1: val[15:8]  <= rd_data;
                    2'd2: val[23:16] <= rd_data;
                    default: ;
                endcase
            end
        end

        if (item_now) begin
            case (ipfx[3:2])
                // ------------------------------------------------ global
                2'b01: case (ipfx[7:4])
                    4'h0: page   <= ival[15:0];
                    4'h1: if (MEDIA) begin                  // Logical Minimum
                        lmin_le1 <= ~(|ival[31:1]);         // magnitude 0 or 1
                        lmin0    <= ival[0];
                    end
                    4'h7: rsize  <= ival8;
                    4'h9: rcount <= ival8;
                    4'h8: if (!had_id || ival[7:0] != rid) begin   // Report ID: another report
                        if (c_x && c_y) begin
                            locked <= 1'b1;
                        end else if (!locked) begin
                            c_btn <= 1'b0;  c_x <= 1'b0;  c_y <= 1'b0;  c_wh <= 1'b0;
                            c_pan <= 1'b0;
                        end
                        if (c_karr || c_kbm) begin
                            k_locked <= 1'b1;
                        end else if (!k_locked) begin
                            c_kmod <= 1'b0;
                        end
                        rid    <= ival[7:0];
                        had_id <= 1'b1;
                        // a consumer report just ended: its length is known now
                        if (MEDIA && c_carr && !c_cdone) begin
                            c_cdone <= 1'b1;
                            c_clen  <= (bitpos[9:3] > 7'd16) ? 5'd0 : bitpos[7:3];
                        end
                        if (sv_ok && ival[7:0] == sv_rid) begin
                            bitpos <= sv_bitpos;        // it goes on where it stopped
                            ovf    <= sv_ovf;
                        end else begin
                            bitpos <= 10'd8;            // byte 0 of the report is the ID
                            ovf    <= 1'b0;
                        end
                        // Remember the report being left.  One that never got past
                        // its ID byte (no Input fields) does not push out what is
                        // remembered: that one may still come back.
                        if (had_id && !(sv_ok && ival[7:0] != sv_rid && bitpos == 10'd8)) begin
                            sv_ok     <= 1'b1;
                            sv_rid    <= rid;
                            sv_bitpos <= bitpos;
                            sv_ovf    <= ovf;
                        end
                    end
                    default: ;
                endcase

                // ------------------------------------------------ local
                2'b10: case (ipfx[7:4])
                    4'h0: begin                         // Usage
                        // A 4-byte usage carries its own page, so bind it now; a short
                        // usage is bound by value and rechecked against the page at the
                        // main item (recorded by the *_short bits).
                        if (!u1_set) begin
                            u1_set <= 1'b1;  u1 <= uval;  u1p <= upage;  u1_short <= !isz4;
                        end
                        if ((isz4 ? upage == 16'd9 : 1'b1) && !btn_s) begin
                            btn_s     <= 1'b1;
                            btn_short <= !isz4;
                        end
                        if (uval == 16'h0238 && !ucnt[3] && !pan_s && (isz4 ? upage == 16'h000C : 1'b1)) begin
                            pan_s <= 1'b1;  pan_i <= ucnt[2:0];  pan_short <= !isz4;
                        end
                        if (!ucnt[3] && (isz4 ? upage == 16'd1 : 1'b1)) begin
                            if (uval == 16'h30 && !x_s)  begin x_s  <= 1'b1;  x_i  <= ucnt[2:0];  x_short  <= !isz4; end
                            if (uval == 16'h31 && !y_s)  begin y_s  <= 1'b1;  y_i  <= ucnt[2:0];  y_short  <= !isz4; end
                            if (uval == 16'h38 && !wh_s) begin wh_s <= 1'b1;  wh_i <= ucnt[2:0];  wh_short <= !isz4; end
                        end
                        if (!ucnt[3]) ucnt <= ucnt + 4'd1;
                    end
                    4'h1: begin                         // Usage Minimum
                        umin       <= uval;
                        uminp      <= upage;
                        umin_short <= !isz4;
                        rng_s      <= 1'b1;
                        if ((isz4 ? upage == 16'd9 : 1'b1) && !btn_s) begin
                            btn_s     <= 1'b1;
                            btn_short <= !isz4;
                        end
                    end
                    4'h2: begin                         // Usage Maximum
                        if (rx_in && !x_s  && rx_at < 16'd8) begin x_s  <= 1'b1;  x_i  <= rx_at[2:0];  x_short  <= umin_short; end
                        if (ry_in && !y_s  && ry_at < 16'd8) begin y_s  <= 1'b1;  y_i  <= ry_at[2:0];  y_short  <= umin_short; end
                        if (rw_in && !wh_s && rw_at < 16'd8) begin wh_s <= 1'b1;  wh_i <= rw_at[2:0];  wh_short <= umin_short; end
                        if (rng_ok) ucnt <= (rng_cnt > 17'd8) ? 4'd8 : rng_cnt[3:0];
                    end
                    default: ;
                endcase

                // ------------------------------------------------ main
                2'b00: begin
                    case (ipfx[7:4])
                        4'h8: begin                     // Input
                            if (take) begin
                                if (btn_s && (btn_short ? page == 16'd9 : 1'b1) && !c_btn && rsize == 8'd1) begin
                                    c_btn     <= 1'b1;
                                    c_btn_bit <= bitpos;
                                    c_btn_n   <= (rcount > 8'd16) ? 5'd16 : rcount[4:0];
                                    c_id      <= rid;
                                end
                                if (x_s && (x_short ? page == 16'd1 : 1'b1) && {5'd0, x_i} < rcount && !c_x && !x_bit[10]) begin
                                    c_x <= 1'b1;  c_x_bit <= x_bit[9:0];  c_x_w <= rsize;
                                    c_id <= rid;
                                end
                                if (y_s && (y_short ? page == 16'd1 : 1'b1) && {5'd0, y_i} < rcount && !c_y && !y_bit[10]) begin
                                    c_y <= 1'b1;  c_y_bit <= y_bit[9:0];  c_y_w <= rsize;
                                end
                                if (wh_s && (wh_short ? page == 16'd1 : 1'b1) && {5'd0, wh_i} < rcount && !c_wh && !wh_bit[10]) begin
                                    c_wh <= 1'b1;  c_wh_bit <= wh_bit[9:0];  c_wh_w <= rsize;
                                end
                                if (pan_s && (pan_short ? page == 16'h000C : 1'b1) && {5'd0, pan_i} < rcount && !c_pan && rsize == 8'd8 &&
                                    bitpos[2:0] == 3'd0 && pan_byte[7:6] == 2'd0) begin
                                    c_pan <= 1'b1;  c_pan_off <= pan_byte[5:0];
                                end
                            end
                            if (ktake && ival[1] && rsize == 8'd1) begin        // Variable
                                if (umin == 16'hE0 && rcount == 8'd8) begin
                                    if (!c_kmod) begin
                                        c_kmod <= 1'b1;  c_kmod_bit <= bitpos;  c_kid <= rid;
                                    end
                                end else if (!c_kbm && umin[15:8] == 8'd0) begin
                                    c_kbm <= 1'b1;  c_kbm_bit <= bitpos;  c_kid <= rid;
                                    c_kbm_first <= umin[7:0];  c_kbm_n <= rcount;
                                end
                            end
                            if (ktake && !ival[1] && rsize == 8'd8 && !c_karr) begin  // Array
                                c_karr <= 1'b1;  c_karr_bit <= bitpos;  c_kid <= rid;
                                c_karr_n <= (rcount > 8'd15) ? 4'd15 : rcount[3:0];
                            end
                            // consumer carrier: a byte-aligned usage array on the Consumer
                            // page whose element value is the usage (Logical Min = Usage Min,
                            // both 0 or 1).  8- or 16-bit elements; a bitmap or a named-usage
                            // array is not this.
                            if (MEDIA && in_cons && !c_carr && !ovf && !ival[0] && !ival[1] &&
                                (rsize == 8'd8 || rsize == 8'd16) && rcount != 8'd0 &&
                                rng_s && umin_pg == 16'h000C && umin[15:1] == 15'd0 &&
                                lmin_le1 && (lmin0 == umin[0]) &&
                                bitpos[2:0] == 3'd0 && bitpos[9:7] == 3'd0) begin
                                c_carr <= 1'b1;
                                c_coff <= bitpos[6:3];
                                c_c16  <= rsize[4];
                                c_cid  <= rid;
                            end
                            if (|next_pos[16:10]) ovf <= 1'b1;
                            bitpos <= next_pos[9:0];
                        end
                        4'hA: begin                     // Collection
                            if (depth == 4'd0)
                            begin
                                in_mouse <= ival[7:0] == 8'd1 && !(|ival[31:8]) && u1_set &&
                                            u1_pg == 16'd1 && (u1 == 16'd2 || u1 == 16'd1);
                                in_kbd   <= ival[7:0] == 8'd1 && !(|ival[31:8]) && u1_set &&
                                            u1_pg == 16'd1 && (u1 == 16'd6 || u1 == 16'd7);
                                in_cons  <= MEDIA && ival[7:0] == 8'd1 && !(|ival[31:8]) && u1_set &&
                                            u1_pg == 16'h000C && u1 == 16'd1;
                            end
                            if (depth != 4'hF) depth <= depth + 4'd1;
                        end
                        4'hC: begin                     // End Collection
                            if (depth == 4'd1) begin
                                in_mouse <= 1'b0;
                                in_kbd   <= 1'b0;
                                in_cons  <= 1'b0;
                            end
                            if (depth != 4'd0) depth <= depth - 4'd1;
                        end
                        default: ;                      // Output, Feature
                    endcase
                    ucnt <= 4'd0;  u1_set <= 1'b0;  umin <= 16'd0;  uminp <= 16'd0;
                    x_s <= 1'b0;  y_s <= 1'b0;  wh_s <= 1'b0;  btn_s <= 1'b0;  rng_s <= 1'b0;
                    pan_s <= 1'b0;
                    u1_short <= 1'b0;  umin_short <= 1'b0;  pan_short <= 1'b0;
                    x_short <= 1'b0;  y_short <= 1'b0;  wh_short <= 1'b0;  btn_short <= 1'b0;
                end
                default: ;
            endcase
        end

        // a good packet: keep it, and report what is known so far
        if (rd_commit) begin
            sv <= `HID_DESC_STATE;
            if (c_x && c_y) begin
                desc_valid     <= 1'b1;
                desc_known     <= 1'b1;
                desc_m_unsup   <= !xy_ok;
                desc_m_id      <= c_id;
                desc_m_btn_off <= c_btn_bit[8:3];
                desc_m_btn_n   <= btn_ok ? c_btn_n : 5'd0;
                desc_m_x_off   <= c_x_bit[8:3];
                desc_m_x_w     <= xy_ok ? c_x_w[4:0] : 5'd0;
                desc_m_y_off   <= c_y_bit[8:3];
                desc_m_y_w     <= xy_ok ? c_y_w[4:0] : 5'd0;
                desc_m_wh_off  <= c_wh_bit[8:3];
                desc_m_wh_w    <= wh_ok ? c_wh_w[4:0] : 5'd0;
                desc_m_pan_ok  <= c_pan;
                desc_m_pan_off <= c_pan_off;
            end
            if (c_karr || c_kbm) begin
                desc_k_valid    <= 1'b1;
                desc_k_known    <= 1'b1;
                desc_k_id       <= c_kid;
                desc_k_mod_ok   <= c_kmod && onbyte(c_kmod_bit);
                desc_k_mod_off  <= c_kmod_bit[8:3];
                desc_k_keys_off <= c_karr_bit[8:3];
                desc_k_n_keys   <= (c_karr && onbyte(c_karr_bit)) ? c_karr_n : 4'd0;
                desc_k_bm_off   <= c_kbm_bit[8:3];
                desc_k_bm_first <= c_kbm_first;
                desc_k_bm_n     <= (c_kbm && onbyte(c_kbm_bit)) ? c_kbm_n : 8'd0;
            end
            if (MEDIA && c_carr) begin
                desc_c_valid <= 1'b1;
                desc_c_known <= 1'b1;
                desc_c_id    <= c_cid;
                desc_c_off   <= c_coff;
                desc_c_16    <= c_c16;
                desc_c_len   <= c_cdone ? c_clen
                                        : ((bitpos[9:3] > 7'd16) ? 5'd0 : bitpos[7:3]);
            end
        end
        // a bad one: the host will ask for it again
        if (rd_undo) `HID_DESC_STATE <= sv;

        if (rst || clear || rd_start) begin
            `HID_DESC_STATE <= {SW{1'b0}};
            sv <= {SW{1'b0}};
        end
        if (rst || clear) begin
            desc_valid <= 1'b0;  desc_known <= 1'b0;  desc_m_unsup <= 1'b0;  desc_m_id <= 8'd0;
            desc_m_btn_off <= 6'd0;  desc_m_btn_n <= 5'd0;
            desc_m_x_off <= 6'd0;  desc_m_x_w <= 5'd0;
            desc_m_y_off <= 6'd0;  desc_m_y_w <= 5'd0;
            desc_m_wh_off <= 6'd0;  desc_m_wh_w <= 5'd0;
            desc_m_pan_ok <= 1'b0;  desc_m_pan_off <= 6'd0;
            desc_k_valid <= 1'b0;  desc_k_known <= 1'b0;  desc_k_id <= 8'd0;
            desc_k_mod_ok <= 1'b0;  desc_k_mod_off <= 6'd0;
            desc_k_keys_off <= 6'd0;  desc_k_n_keys <= 4'd0;
            desc_k_bm_off <= 6'd0;  desc_k_bm_first <= 8'd0;  desc_k_bm_n <= 8'd0;
            desc_c_valid <= 1'b0;  desc_c_known <= 1'b0;  desc_c_id <= 8'd0;
            desc_c_off <= 4'd0;  desc_c_16 <= 1'b0;  desc_c_len <= 5'd0;
        end
    end

    `undef HID_DESC_STATE
endmodule

`default_nettype wire
