// hid_inject.v  -  changing and adding mouse and keyboard reports (skeleton)
//
// STATUS: layout only.  The ports, the split into modules and the simple parts are
// written; every "TODO" is open.  Not instantiated in usb_relay_core yet, not tested,
// never run on hardware.  Plan: docs/INJECTION-DESIGN.md, sections 2 to 7.
//
// Where it sits (clk60 domain, high-speed path first):
//
//   km_cmd (AUX lane)  --mv_* / btn_* / key_*-->  hid_inj_state  --take values-->
//                                                      |
//   hs_channel source bytes (device -> host) --> hid_hs_rewrite --> to the host PHY
//                                                      |
//   usb_parser (rpt_*, mouse_rpt, kbd_rpt) ----> physical buttons / keys, commit on ACK
//
//   hid_map         where each field sits in a report.  Boot-protocol layout for now;
//                   later filled from the HID report descriptor the parser follows.
//   hid_inj_state   what is waiting to be injected: motion accumulators, injected and
//                   blocked buttons, injected and blocked keys.  Hands out a "take" for
//                   the next report (clamped to the field width) and only removes it
//                   from the accumulators when the host ACKs that report.
//   hid_hs_rewrite  high speed: changes report bytes as they pass (add to X/Y/wheel,
//                   OR/AND buttons, insert/remove keys) and replaces the two CRC16 bytes
//                   with the CRC of the changed packet.  Two-byte hold-back.
//   hid_build       idle device (NAK): builds a whole report from the map and the take
//                   values, to send in place of the device's answer.  Stub.
//   hid_inject      the wrapper that ties the four together.
//
// Not covered here, still to design:
//   - full/low speed: bit-serial adder and CRC on the repeater's bit stream, plus the
//     few-bit output delay for bit stuffing (INJECTION-DESIGN.md section 2).
//   - suppressing the device's answer (corrupting the IN token) and absorbing the
//     host's ACK for a built report; data-toggle fix-up afterwards (sections 3 and 7).
//   - report IDs, non-byte-aligned fields, 12-bit X/Y packed into 3 bytes.

`default_nettype none

// -------------------------------------------------------------------------------------
// Report layout.  Byte offsets inside the report payload (after the PID, before CRC).
// A width of 0 means "field not present".
// -------------------------------------------------------------------------------------
module hid_map (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear,           // device gone: back to boot layout

    // TODO: feed from usb_parser once it extracts field positions from the HID report
    // descriptor (usage page 1: X 0x30, Y 0x31, wheel 0x38; page 9 buttons; page 0x0C
    // AC Pan 0x238; page 7 keyboard).  Until then the boot layout below is used.
    input  wire        desc_valid,
    input  wire [7:0]  desc_m_id,       // report ID, 0 = reports have no ID byte
    input  wire [5:0]  desc_m_btn_off,
    input  wire [5:0]  desc_m_x_off,
    input  wire [4:0]  desc_m_x_w,      // 8 or 16 for now
    input  wire [5:0]  desc_m_y_off,
    input  wire [4:0]  desc_m_y_w,
    input  wire [5:0]  desc_m_wh_off,
    input  wire [4:0]  desc_m_wh_w,

    output reg  [7:0]  m_id,
    output reg  [5:0]  m_btn_off,
    output reg  [5:0]  m_x_off,
    output reg  [4:0]  m_x_w,
    output reg  [5:0]  m_y_off,
    output reg  [4:0]  m_y_w,
    output reg  [5:0]  m_wh_off,
    output reg  [4:0]  m_wh_w,

    // keyboard: boot layout only (modifiers byte 0, keys bytes 2..7)
    // TODO: NKRO bitmap keyboards (one bit per usage) need their own field kind.
    output wire [5:0]  k_mod_off,
    output wire [5:0]  k_keys_off,
    output wire [2:0]  k_n_keys
);
    assign k_mod_off  = 6'd0;
    assign k_keys_off = 6'd2;
    assign k_n_keys   = 3'd6;

    always @(posedge clk) begin
        if (rst || clear) begin
            m_id      <= 8'd0;          // boot mouse: buttons, X, Y, wheel, 8 bits each
            m_btn_off <= 6'd0;
            m_x_off   <= 6'd1;  m_x_w  <= 5'd8;
            m_y_off   <= 6'd2;  m_y_w  <= 5'd8;
            m_wh_off  <= 6'd3;  m_wh_w <= 5'd8;
        end else if (desc_valid) begin
            m_id      <= desc_m_id;
            m_btn_off <= desc_m_btn_off;
            m_x_off   <= desc_m_x_off;   m_x_w  <= desc_m_x_w;
            m_y_off   <= desc_m_y_off;   m_y_w  <= desc_m_y_w;
            m_wh_off  <= desc_m_wh_off;  m_wh_w <= desc_m_wh_w;
        end
    end
endmodule

// -------------------------------------------------------------------------------------
// Injection state.  Accumulates commands from km_cmd and hands out per-report values.
// -------------------------------------------------------------------------------------
module hid_inj_state (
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

    // report cycle: latch a take at the start of a mouse report, commit or drop it when
    // the host answers.  TODO: drive from the packet tracker (DATA from the mouse
    // endpoint, then the host's ACK or a timeout / bad CRC).
    input  wire        m_start,
    input  wire        m_ack,
    input  wire        m_lost,

    output reg  [15:0] take_x,          // signed, already clamped to the field width
    output reg  [15:0] take_y,
    output reg  [15:0] take_wh,
    output wire        inj_moving,      // to km_cmd

    // buttons, applied as  out = (phys & ~btn_clr) | btn_set
    output wire [4:0]  btn_set,
    output wire [4:0]  btn_clr,
    output wire [5:0]  axis_block,

    // keys: injected presses (up to 6 usages) and blocked usages (up to 4)
    output reg  [47:0] key_inj,         // 6 x 8-bit usage, 0 = empty slot
    output reg  [31:0] key_blk          // 4 x 8-bit usage, 0 = empty slot
);
    reg signed [31:0] acc_x, acc_y, acc_wh;

    assign mv_ready   = 1'b1;
    assign key_ready  = 1'b1;
    assign inj_moving = (acc_x != 0) || (acc_y != 0) || (acc_wh != 0);
    assign btn_set    = btn_force_on;
    assign btn_clr    = btn_force_off | btn_lock;
    assign axis_block = axis_lock;

    // clamp an accumulator to a signed field of width w (8 or 16)
    function [15:0] clamp;
        input signed [31:0] v;
        input [4:0]         w;
        begin
            if (w == 5'd8)
                clamp = (v > 127) ? 16'sd127 : (v < -128) ? -16'sd128 : v[15:0];
            else if (w == 5'd16)
                clamp = (v > 32767) ? 16'sh7fff : (v < -32768) ? 16'sh8000 : v[15:0];
            else
                clamp = 16'd0;          // field absent or width not handled yet
        end
    endfunction

    integer i;
    reg     placed;

    always @(posedge clk) begin
        if (rst || clear) begin
            acc_x <= 0;  acc_y <= 0;  acc_wh <= 0;
            take_x <= 0; take_y <= 0; take_wh <= 0;
            key_inj <= 48'd0;
            key_blk <= 32'd0;
        end else begin
            // motion in
            if (mv_valid) begin
                case (mv_kind)
                    2'd0: begin
                        acc_x <= acc_x + $signed(mv_x);
                        acc_y <= acc_y + $signed(mv_y);
                    end
                    2'd1: acc_wh <= acc_wh + $signed(mv_x);
                    2'd2: ;             // TODO: pan needs an AC Pan field in the map
                    2'd3: begin acc_x <= 0; acc_y <= 0; acc_wh <= 0; end
                endcase
            end

            // report cycle
            if (m_start) begin
                take_x  <= clamp(acc_x,  m_x_w);
                take_y  <= clamp(acc_y,  m_y_w);
                take_wh <= clamp(acc_wh, m_wh_w);
            end else if (m_ack) begin
                // TODO: a move arriving in the same cycle as m_ack is lost here
                acc_x  <= acc_x  - $signed(take_x);
                acc_y  <= acc_y  - $signed(take_y);
                acc_wh <= acc_wh - $signed(take_wh);
                take_x <= 0; take_y <= 0; take_wh <= 0;
            end else if (m_lost) begin
                take_x <= 0; take_y <= 0; take_wh <= 0;     // stays in the accumulator
            end

            // keys (keyboard page only, usage < 256)
            // TODO: soft release vs forced release, modifiers (E0..E7) into the
            // modifier byte instead of a slot, km.string timing, media keys.
            if (key_valid && key_class == 2'd1) begin
                placed = 1'b0;
                case (key_action)
                    3'd1: for (i = 0; i < 6; i = i + 1)
                              if (!placed && key_inj[8*i +: 8] == 8'd0) begin
                                  key_inj[8*i +: 8] <= key_usage[7:0];
                                  placed = 1'b1;
                              end
                    3'd0, 3'd2: for (i = 0; i < 6; i = i + 1)
                              if (key_inj[8*i +: 8] == key_usage[7:0])
                                  key_inj[8*i +: 8] <= 8'd0;
                    3'd3: for (i = 0; i < 4; i = i + 1)
                              if (!placed && key_blk[8*i +: 8] == 8'd0) begin
                                  key_blk[8*i +: 8] <= key_usage[7:0];
                                  placed = 1'b1;
                              end
                    3'd4: for (i = 0; i < 4; i = i + 1)
                              if (key_blk[8*i +: 8] == key_usage[7:0])
                                  key_blk[8*i +: 8] <= 8'd0;
                    3'd5: key_inj <= 48'd0;
                    3'd6: key_blk <= 32'd0;
                    default: ;
                endcase
            end
        end
    end
endmodule

// -------------------------------------------------------------------------------------
// High-speed byte rewrite.  Sits on the device -> host byte stream.  Bytes of packets
// that are not marked as reports pass through unchanged (still with the 2-byte delay).
//
// A report packet is  PID, payload..., CRC16 lo, CRC16 hi.  The last two bytes are only
// known to be the CRC at end of packet, so two bytes are always held back: at s_eop the
// two held bytes are dropped and the CRC of the (changed) payload is sent instead.
// -------------------------------------------------------------------------------------
module hid_hs_rewrite (
    input  wire        clk,
    input  wire        rst,

    // source (device side PHY, as hs_channel sees it)
    input  wire        s_sop,
    input  wire        s_valid,
    input  wire [7:0]  s_data,
    input  wire        s_eop,
    input  wire        s_is_rpt,        // TODO: from the packet tracker: this DATA packet
    input  wire [1:0]  s_kind,          //   answers an IN on a mouse (2) / keyboard (1) EP

    // map
    input  wire [7:0]  m_id,
    input  wire [5:0]  m_btn_off,
    input  wire [5:0]  m_x_off,
    input  wire [4:0]  m_x_w,
    input  wire [5:0]  m_y_off,
    input  wire [4:0]  m_y_w,
    input  wire [5:0]  m_wh_off,
    input  wire [4:0]  m_wh_w,
    input  wire [5:0]  k_mod_off,
    input  wire [5:0]  k_keys_off,
    input  wire [2:0]  k_n_keys,

    // what to apply
    input  wire [15:0] take_x,
    input  wire [15:0] take_y,
    input  wire [15:0] take_wh,
    input  wire [4:0]  btn_set,
    input  wire [4:0]  btn_clr,
    input  wire [5:0]  axis_block,
    input  wire [47:0] key_inj,
    input  wire [31:0] key_blk,

    // to the host side PHY
    output reg         o_sop,
    output reg         o_valid,
    output reg  [7:0]  o_data,
    output reg         o_eop
);
    // USB CRC16: poly 0x8005 reflected (0xA001), init 0xFFFF, sent inverted, low byte
    // first.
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
    reg [5:0]  idx;                     // payload byte number (0 = first after PID)
    reg        cy_x, cy_y, cy_wh;       // carries from a 16-bit field's low byte
    reg [15:0] crc;
    reg [7:0]  h0, h1;                  // hold-back: h1 is older
    reg [1:0]  nh;                      // bytes held
    reg [2:0]  kslot;                   // next injected key to place

    // TODO: report IDs (m_id != 0): payload byte 0 is the ID, only rewrite when it
    // matches, and the offsets count from there.
    // TODO: saturation.  The adds below wrap.  The hold-back already keeps a 16-bit
    // field's low byte until its high byte has arrived, so clamping can be done here.
    // TODO: axis_block (zero the physical part before adding).

    // one payload byte, changed
    function [8:0] add8;                // {carry, sum}
        input [7:0] a, b;
        input       ci;
        add8 = {1'b0, a} + {1'b0, b} + {8'd0, ci};
    endfunction

    reg [7:0] b;
    reg [8:0] t;
    integer   j;
    reg       is_blk, inj_here;

    always @(*) begin
        b        = s_data;
        t        = 9'd0;
        is_blk   = 1'b0;
        inj_here = 1'b0;
        if (active && kind == 2'd2) begin
            if (idx == m_btn_off)
                b = (s_data & ~{3'd0, btn_clr}) | {3'd0, btn_set};
            if (m_x_w != 0 && idx == m_x_off)           begin t = add8(s_data, take_x[7:0], 1'b0); b = t[7:0]; end
            if (m_x_w == 16 && idx == m_x_off + 6'd1)   begin t = add8(s_data, take_x[15:8], cy_x); b = t[7:0]; end
            if (m_y_w != 0 && idx == m_y_off)           begin t = add8(s_data, take_y[7:0], 1'b0); b = t[7:0]; end
            if (m_y_w == 16 && idx == m_y_off + 6'd1)   begin t = add8(s_data, take_y[15:8], cy_y); b = t[7:0]; end
            if (m_wh_w != 0 && idx == m_wh_off)         begin t = add8(s_data, take_wh[7:0], 1'b0); b = t[7:0]; end
            if (m_wh_w == 16 && idx == m_wh_off + 6'd1) begin t = add8(s_data, take_wh[15:8], cy_wh); b = t[7:0]; end
        end else if (active && kind == 2'd1) begin
            // TODO: injected/blocked modifiers into k_mod_off
            if (idx >= k_keys_off && idx < k_keys_off + {3'd0, k_n_keys}) begin
                is_blk = 1'b0;
                for (j = 0; j < 4; j = j + 1)
                    if (key_blk[8*j +: 8] != 8'd0 && key_blk[8*j +: 8] == s_data)
                        is_blk = 1'b1;
                if (is_blk) b = 8'd0;
                // empty slot: put the next injected key in.  TODO: skip keys the
                // keyboard already reports, and keep slots packed to the front.
                inj_here = (b == 8'd0) && (kslot < 3'd6);
                if (inj_here) b = key_inj[8*kslot +: 8];
            end
        end
    end

    always @(posedge clk) begin
        o_sop   <= 1'b0;
        o_valid <= 1'b0;
        o_eop   <= 1'b0;
        if (rst) begin
            active <= 1'b0;
            nh     <= 2'd0;
        end else if (s_sop) begin
            // PID goes straight through; payload starts after it
            o_sop   <= 1'b1;
            o_valid <= 1'b1;
            o_data  <= s_data;
            active  <= s_is_rpt;
            kind    <= s_kind;
            idx     <= 6'd0;
            crc     <= 16'hFFFF;
            nh      <= 2'd0;
            kslot   <= 3'd0;
            {cy_x, cy_y, cy_wh} <= 3'b000;
        end else if (s_valid) begin
            // the byte leaving the hold-back is final payload: count it in the CRC
            if (nh == 2'd2) begin
                o_valid <= 1'b1;
                o_data  <= h1;
                crc     <= crc16_byte(crc, h1);
            end
            h1 <= h0;
            h0 <= active ? b : s_data;
            nh <= (nh == 2'd2) ? 2'd2 : nh + 2'd1;
            if (idx != 6'd63) idx <= idx + 6'd1;
            if (active && kind == 2'd2) begin
                if (idx == m_x_off)  cy_x  <= t[8];
                if (idx == m_y_off)  cy_y  <= t[8];
                if (idx == m_wh_off) cy_wh <= t[8];
            end
            if (active && kind == 2'd1 && inj_here) kslot <= kslot + 3'd1;
        end else if (s_eop) begin
            // The two held bytes (h1, h0) are the device's CRC, and crc now covers
            // exactly the payload that was sent.
            // TODO: send ~crc[7:0] then ~crc[15:8] in their place (h1, h0 unchanged
            // for packets that were not changed), then o_eop.  Needs a 2-cycle tail
            // state, one byte per cycle to the PHY, matched to hs_channel's
            // t_req/t_pop pacing; left open until the cushion question in
            // hs_channel.v is settled.  As written, the CRC bytes are dropped.
            o_eop  <= 1'b1;
            active <= 1'b0;
        end
    end
endmodule

// -------------------------------------------------------------------------------------
// Report builder for an idle device (INJECTION-DESIGN.md sections 3 and 7).  Stub.
// -------------------------------------------------------------------------------------
module hid_build (
    input  wire          clk,
    input  wire          rst,
    input  wire          go,            // TODO: from the poll tracker: answer this IN
    input  wire          data1,         // data toggle the host expects
    input  wire [1:0]    kind,
    input  wire [127:0]  last_rpt,      // last good report of that kind (parser latch)
    input  wire [6:0]    last_len,
    // map, take values, buttons and keys as in hid_hs_rewrite (TODO: add)
    output wire          o_sop,
    output wire          o_valid,
    output wire [7:0]    o_data,
    output wire          o_eop,
    output wire          busy
);
    // TODO: PID (DATA0/DATA1), last_rpt with motion fields zeroed and the take values
    // written in, buttons as last reported with btn_set/btn_clr applied, CRC16.
    assign o_sop   = 1'b0;
    assign o_valid = 1'b0;
    assign o_data  = 8'd0;
    assign o_eop   = 1'b0;
    assign busy    = 1'b0;
endmodule

// -------------------------------------------------------------------------------------
// Wrapper.  TODO: instantiate in usb_relay_core between hs_channel's device->host
// source and the host PHY, and wire usb_sniffer / km_cmd to it.
// -------------------------------------------------------------------------------------
module hid_inject (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear,

    // km_cmd
    input  wire        mv_valid,
    output wire        mv_ready,
    input  wire [1:0]  mv_kind,
    input  wire        mv_now,
    input  wire [15:0] mv_x,
    input  wire [15:0] mv_y,
    input  wire [4:0]  btn_force_on,
    input  wire [4:0]  btn_force_off,
    input  wire [4:0]  btn_lock,
    input  wire [5:0]  axis_lock,
    input  wire        key_valid,
    output wire        key_ready,
    input  wire [1:0]  key_class,
    input  wire [15:0] key_usage,
    input  wire [2:0]  key_action,
    output wire [4:0]  phys_btn,
    output wire        inj_moving,

    // usb_parser
    input  wire [127:0] mouse_rpt,
    input  wire [127:0] kbd_rpt,

    // packet tracker (TODO: not built)
    input  wire        m_start,
    input  wire        m_ack,
    input  wire        m_lost,
    input  wire        s_is_rpt,
    input  wire [1:0]  s_kind,

    // HS device -> host byte stream
    input  wire        s_sop,
    input  wire        s_valid,
    input  wire [7:0]  s_data,
    input  wire        s_eop,
    output wire        o_sop,
    output wire        o_valid,
    output wire [7:0]  o_data,
    output wire        o_eop
);
    wire [7:0]  m_id;
    wire [5:0]  m_btn_off, m_x_off, m_y_off, m_wh_off, k_mod_off, k_keys_off;
    wire [4:0]  m_x_w, m_y_w, m_wh_w;
    wire [2:0]  k_n_keys;
    wire [15:0] take_x, take_y, take_wh;
    wire [4:0]  btn_set, btn_clr;
    wire [5:0]  axis_block;
    wire [47:0] key_inj;
    wire [31:0] key_blk;

    // TODO: take the button byte offset from the map instead of byte 0
    assign phys_btn = mouse_rpt[4:0];

    hid_map u_map (
        .clk(clk), .rst(rst), .clear(clear),
        .desc_valid(1'b0), .desc_m_id(8'd0), .desc_m_btn_off(6'd0),
        .desc_m_x_off(6'd0), .desc_m_x_w(5'd0), .desc_m_y_off(6'd0), .desc_m_y_w(5'd0),
        .desc_m_wh_off(6'd0), .desc_m_wh_w(5'd0),
        .m_id(m_id), .m_btn_off(m_btn_off), .m_x_off(m_x_off), .m_x_w(m_x_w),
        .m_y_off(m_y_off), .m_y_w(m_y_w), .m_wh_off(m_wh_off), .m_wh_w(m_wh_w),
        .k_mod_off(k_mod_off), .k_keys_off(k_keys_off), .k_n_keys(k_n_keys)
    );

    hid_inj_state u_state (
        .clk(clk), .rst(rst), .clear(clear),
        .mv_valid(mv_valid), .mv_ready(mv_ready), .mv_kind(mv_kind), .mv_now(mv_now),
        .mv_x(mv_x), .mv_y(mv_y),
        .btn_force_on(btn_force_on), .btn_force_off(btn_force_off), .btn_lock(btn_lock),
        .axis_lock(axis_lock),
        .key_valid(key_valid), .key_ready(key_ready), .key_class(key_class),
        .key_usage(key_usage), .key_action(key_action),
        .m_x_w(m_x_w), .m_y_w(m_y_w), .m_wh_w(m_wh_w),
        .m_start(m_start), .m_ack(m_ack), .m_lost(m_lost),
        .take_x(take_x), .take_y(take_y), .take_wh(take_wh), .inj_moving(inj_moving),
        .btn_set(btn_set), .btn_clr(btn_clr), .axis_block(axis_block),
        .key_inj(key_inj), .key_blk(key_blk)
    );

    hid_hs_rewrite u_rw (
        .clk(clk), .rst(rst),
        .s_sop(s_sop), .s_valid(s_valid), .s_data(s_data), .s_eop(s_eop),
        .s_is_rpt(s_is_rpt), .s_kind(s_kind),
        .m_id(m_id), .m_btn_off(m_btn_off), .m_x_off(m_x_off), .m_x_w(m_x_w),
        .m_y_off(m_y_off), .m_y_w(m_y_w), .m_wh_off(m_wh_off), .m_wh_w(m_wh_w),
        .k_mod_off(k_mod_off), .k_keys_off(k_keys_off), .k_n_keys(k_n_keys),
        .take_x(take_x), .take_y(take_y), .take_wh(take_wh),
        .btn_set(btn_set), .btn_clr(btn_clr), .axis_block(axis_block),
        .key_inj(key_inj), .key_blk(key_blk),
        .o_sop(o_sop), .o_valid(o_valid), .o_data(o_data), .o_eop(o_eop)
    );

    // hid_build: not instantiated until the poll tracker exists.
endmodule

`default_nettype wire
