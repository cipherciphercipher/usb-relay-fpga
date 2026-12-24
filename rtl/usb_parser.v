// usb_parser.v
//
// Watches every packet that crosses the relay and picks out the reports of mouse and
// keyboard interfaces.  Read-only: nothing in here drives a PHY or touches the relay's
// data path, so the pass-through is neither delayed nor altered.
//
//   usb_sniffer      what usb_relay_core instantiates.  Collects packets from both
//                    speeds' data paths into one byte stream:
//                      full / low speed  fsls_rx decodes the repeater's own output (the
//                                        exact line state being re-driven), clk_fast,
//                                        then usb_evfifo carries the bytes to clk60
//                      high speed        the bytes both PHYs deliver to hs_channel
//   usb_parser       packet, transaction and enumeration layer (clk60):
//                      PID check, CRC5 on tokens and SPLIT, CRC16 on data
//                      control transfers: SET_ADDRESS, SET_CONFIGURATION,
//                        GET_DESCRIPTOR(configuration) and GET_DESCRIPTOR(HID report)
//                        are followed as they stream past, nothing is buffered
//                      endpoint table: every HID interrupt-IN endpoint found in a
//                        configuration descriptor, marked mouse / keyboard / other
//                      reports: the data of every IN transaction on such an endpoint,
//                        as a live byte stream and latched once its CRC is good
//   hid_desc_fields  (hid_desc.v) reads the mouse's and the keyboard's field positions
//                    out of the HID report descriptor the parser follows; instantiated
//                    in usb_sniffer, which keeps the result of each interface under that
//                    interface's endpoint-table entry
//   fsls_rx          NRZI, bit-stuffing and SYNC/EOP decoder for one full/low-speed bus
//   usb_evfifo       4-entry clock-domain-crossing FIFO, clk_fast -> clk60
//
// Byte events between the layers:  ev_kind  0 data byte, 1 PID byte (first of a
// packet), 2 end of packet, 3 end of packet with a receive error (bit-stuffing error or
// PHY RxError).  ev_dir 0 = sent by the host, 1 = sent by the device side.
//
// Where it stops (see docs/TECHNICAL.md, "Report parser"):
//   - low-speed devices behind a full-speed hub (PRE packets, low-speed rate on a
//     full-speed bus) are not decoded.  Behind a high-speed hub they are, through the
//     split transactions.
//   - high-bandwidth endpoints (DATA2 / MDATA) are not reports.
//   - a combined keyboard + mouse interface is classed by the first application
//     collection of its report descriptor.  An interface that starts with something
//     else (a consumer-control report, say) and has a keyboard or mouse report further
//     in is classed as that.

`default_nettype none

// -------------------------------------------------------------------------------------
// Full/low-speed receiver.  Runs on 5 x FAST_MULT clocks per full-speed bit.
// -------------------------------------------------------------------------------------
module fsls_rx #(
    parameter integer FAST_MULT = 4
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       ls,           // low speed: J is D- high, 1.5 Mb/s
    input  wire       on,           // a packet burst is being repeated (either direction)
    input  wire       dat,          // differential data of that burst
    input  wire       se0,
    input  wire       dir,          // 0 host -> device, 1 device -> host
    output reg        ev_stb,
    output reg  [1:0] ev_kind,
    output reg        ev_dir,
    output reg  [7:0] ev_data,
    output reg        bit_stb,      // one packet bit after SYNC, stuffed bits left out
    output reg        bit_val,
    output reg        bit_end       // SE0: the packet is over
);
    localparam integer P_FS = 5 * FAST_MULT;        // clocks per bit
    localparam integer P_LS = 40 * FAST_MULT;

    localparam [1:0] S_IDLE = 2'd0,     // waiting for the first K
                     S_SYNC = 2'd1,     // in SYNC: zeros until the closing one
                     S_DATA = 2'd2,
                     S_WAIT = 2'd3;     // end of packet seen, waiting for idle

    reg [1:0] st;
    reg       lvl_q, se0_q;
    reg       prev;                     // line level at the previous bit sample
    reg [7:0] cnt;                      // clocks since the last edge, modulo one bit
    reg [2:0] ones;
    reg [2:0] nbit;
    reg [7:0] sr;
    reg       first;
    reg       err;

    wire       j_lvl  = ~ls;
    wire [7:0] per    = ls ? P_LS[7:0] : P_FS[7:0];
    wire [7:0] half   = ls ? (P_LS / 2) : (P_FS / 2);
    wire       edge_c = (se0 != se0_q) || (!se0 && dat != lvl_q);
    wire [7:0] sr_n   = {q_bit, sr[7:1]};

    // Three short steps:
    //   1  sample: the bit counter is at the middle of a bit
    //   2  q_v:    the line was looked at (q_bit: NRZI, no change = 1; q_se0)
    //   3  the state machine acts on what was seen
    reg sample, q_v, q_bit, q_se0;
    reg stuff, last;                    // ones == 6, nbit == 7

    always @(posedge clk) begin
        ev_stb  <= 1'b0;
        bit_stb <= !rst && on && q_v && st == S_DATA && !q_se0 && !stuff;
        bit_val <= q_bit;
        bit_end <= !rst && on && q_v && q_se0 && (st == S_SYNC || st == S_DATA);
        lvl_q  <= dat;
        se0_q  <= se0;
        sample <= (cnt == half);
        q_v    <= sample && (st == S_SYNC || st == S_DATA);
        q_bit  <= (dat == prev);
        q_se0  <= se0;
        if (st == S_IDLE)  prev <= j_lvl;
        else if (sample)   prev <= dat;

        if (rst || !on) begin
            st     <= S_IDLE;
            prev   <= j_lvl;
            lvl_q  <= j_lvl;
            se0_q  <= 1'b0;
            cnt    <= 8'd0;
            err    <= 1'b0;
            sample <= 1'b0;
            q_v    <= 1'b0;
        end else begin
            if (edge_c)                 cnt <= 8'd1;
            else if (cnt == per - 8'd1) cnt <= 8'd0;
            else                        cnt <= cnt + 8'd1;

            case (st)
                S_IDLE: begin
                    err <= 1'b0;
                    if (!se0 && dat != j_lvl) begin
                        st     <= S_SYNC;
                        cnt    <= 8'd1;
                        sample <= 1'b0;
                        q_v    <= 1'b0;
                    end
                end
                S_SYNC: if (q_v) begin
                    if (q_se0) begin
                        st <= S_WAIT;
                    end else if (q_bit) begin
                        st    <= S_DATA;
                        ones  <= 3'd1;
                        nbit  <= 3'd0;
                        stuff <= 1'b0;
                        last  <= 1'b0;
                        first <= 1'b1;
                    end
                end
                S_DATA: if (q_v) begin
                    if (q_se0) begin
                        st      <= S_WAIT;
                        ev_stb  <= !first || err;   // nothing after SYNC: not a packet
                        ev_kind <= err ? 2'd3 : 2'd2;
                        ev_dir  <= dir;
                    end else if (stuff) begin
                        ones  <= 3'd0;              // stuffed bit: dropped
                        stuff <= 1'b0;
                        if (q_bit) err <= 1'b1;     // seven ones: bit-stuffing error
                    end else begin
                        ones  <= q_bit ? ones + 3'd1 : 3'd0;
                        stuff <= q_bit && ones == 3'd5;
                        sr    <= sr_n;
                        nbit  <= nbit + 3'd1;
                        last  <= nbit == 3'd6;
                        if (last) begin
                            ev_stb  <= 1'b1;
                            ev_kind <= first ? 2'd1 : 2'd0;
                            ev_dir  <= dir;
                            ev_data <= sr_n;
                            first   <= 1'b0;
                        end
                    end
                end
                default: begin                      // S_WAIT
                    if (!se0 && dat == j_lvl) st <= S_IDLE;
                end
            endcase
        end
    end
endmodule

// -------------------------------------------------------------------------------------
// Four-entry FIFO from clk_fast to clk60 (Gray-coded pointers, two-flop synchronisers).
// At full speed a byte takes 160 fast clocks, so it never fills; `ovf` says if it did.
// -------------------------------------------------------------------------------------
module usb_evfifo #(
    parameter integer W = 11
) (
    input  wire         wclk,
    input  wire         wrst,
    input  wire         wr,
    input  wire [W-1:0] wdata,
    output reg          ovf,
    input  wire         rclk,
    input  wire         rrst,
    output wire         rvalid,
    output wire [W-1:0] rdata
);
    reg [W-1:0] mem [0:3];
    reg [2:0] wbin, rbin;
    reg [2:0] wgray, rgray;
    reg [2:0] wg_s0, wg_s1, rg_s0, rg_s1;

    wire [2:0] wbin_n  = wbin + 3'd1;
    wire [2:0] rbin_n  = rbin + 3'd1;
    wire       full    = (wgray == {~rg_s1[2:1], rg_s1[0]});

    always @(posedge wclk) begin
        rg_s0 <= rgray;
        rg_s1 <= rg_s0;
        if (wrst) begin
            wbin  <= 3'd0;
            wgray <= 3'd0;
            ovf   <= 1'b0;
        end else if (wr) begin
            if (full) begin
                ovf <= 1'b1;
            end else begin
                mem[wbin[1:0]] <= wdata;
                wbin  <= wbin_n;
                wgray <= wbin_n ^ (wbin_n >> 1);
            end
        end
    end

    assign rvalid = (rgray != wg_s1);
    assign rdata  = mem[rbin[1:0]];

    always @(posedge rclk) begin
        wg_s0 <= wgray;
        wg_s1 <= wg_s0;
        if (rrst) begin
            rbin  <= 3'd0;
            rgray <= 3'd0;
        end else if (rvalid) begin
            rbin  <= rbin_n;
            rgray <= rbin_n ^ (rbin_n >> 1);
        end
    end
endmodule

// -------------------------------------------------------------------------------------
// Packet, transaction and enumeration layer.  clk60.
// -------------------------------------------------------------------------------------
module usb_parser #(
    parameter integer N_EP      = 8,        // endpoint table entries (at most 8)
    parameter integer RPT_BYTES = 16        // bytes of each report kept in the latches
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear,               // device gone or being reset: forget every device

    input  wire        ev_stb,
    input  wire [1:0]  ev_kind,
    input  wire        ev_dir,
    input  wire [7:0]  ev_data,

    // live report stream, payload bytes only (the CRC is held back two bytes and not
    // passed on).  Every byte of every IN data packet from a table endpoint.
    output reg         rpt_byte,
    output reg  [7:0]  rpt_data,
    output reg  [5:0]  rpt_idx,             // byte number in the report (saturates at 63)
    output reg  [1:0]  rpt_kind,            // 1 keyboard, 2 mouse, 3 other HID
    output reg  [2:0]  rpt_slot,            // endpoint table entry
    // end of that packet: rpt_ok = CRC good and not a repeat (same data toggle again)
    output reg         rpt_end,
    output reg         rpt_ok,
    output reg  [6:0]  rpt_len,

    // last good report per kind
    output reg  [RPT_BYTES*8-1:0] mouse_rpt,    // byte 0 in [7:0]
    output reg  [6:0]  mouse_len,
    output reg  [15:0] mouse_cnt,
    output reg  [2:0]  mouse_slot,
    output reg  [RPT_BYTES*8-1:0] kbd_rpt,
    output reg  [6:0]  kbd_len,
    output reg  [15:0] kbd_cnt,
    output reg  [2:0]  kbd_slot,

    // endpoint table, entry i in bits [24*i +: 24]:
    //   [23] valid  [22] configured  [21:20] kind  [19:13] device address
    //   [12:9] endpoint number  [8] spare  [7:0] interface number
    output wire [24*N_EP-1:0] ep_table,

    // statistics (saturating)
    output reg  [15:0] n_pkt,               // packets seen
    output reg  [7:0]  n_bad,               // bad PID check, CRC, length or receive error
    output reg  [7:0]  n_repeat,            // report packets dropped as repeats
    output reg  [7:0]  n_nak,               // NAKs to IN tokens on table endpoints

    // HID report descriptor as it streams past, for hid_desc_fields (hid_desc.v)
    output wire        rd_start,            // GET_DESCRIPTOR(HID report) seen: a new one begins
    output wire        rd_byte,             // next descriptor byte
    output wire [7:0]  rd_data,
    output wire        rd_commit,           // the packet those bytes came in was good
    output wire        rd_undo,             // it was not: it will be sent again
    // the endpoint-table entry of the interface that descriptor belongs to, and what
    // hid_desc_fields found in it (strobes, a clock or two after rd_commit)
    output reg  [2:0]  rd_slot,
    output reg         rd_slot_ok,
    input  wire        rd_has_m,            // it has a mouse report
    input  wire        rd_has_k             // it has a keyboard report
);
    localparam [3:0] P_OUT = 4'h1, P_IN = 4'h9, P_SOF = 4'h5, P_SETUP = 4'hD,
                     P_DATA0 = 4'h3, P_DATA1 = 4'hB, P_DATA2 = 4'h7, P_MDATA = 4'hF,
                     P_ACK = 4'h2, P_NAK = 4'hA, P_STALL = 4'hE, P_NYET = 4'h6,
                     P_SPLIT = 4'h8, P_PING = 4'h4;

    localparam [1:0] K_KBD = 2'd1, K_MOUSE = 2'd2, K_OTHER = 2'd3;

    // ---------------------------------------------------------------- CRC helpers
    function [4:0] crc5_byte(input [4:0] c, input [7:0] d);
        integer i;
        reg [4:0] x;
        begin
            x = c;
            for (i = 0; i < 8; i = i + 1)
                x = (x[0] ^ d[i]) ? ((x >> 1) ^ 5'h14) : (x >> 1);
            crc5_byte = x;
        end
    endfunction

    function [15:0] crc16_byte(input [15:0] c, input [7:0] d);
        integer i;
        reg [15:0] x;
        begin
            x = c ^ {8'h00, d};
            for (i = 0; i < 8; i = i + 1)
                x = x[0] ? ((x >> 1) ^ 16'hA001) : (x >> 1);
            crc16_byte = x;
        end
    endfunction

    // ---------------------------------------------------------------- packet layer
    wire is_pid  = ev_stb && ev_kind == 2'd1;
    wire is_byte = ev_stb && ev_kind == 2'd0;
    wire is_eop  = ev_stb && ev_kind[1];

    reg        in_pkt;
    reg  [3:0] pid;
    reg        pid_ok;
    reg        pdir;
    reg  [6:0] plen;                        // bytes after the PID, saturating
    reg  [4:0] crc5;
    reg [15:0] crc16;
    reg  [7:0] b1, b2, b3;                  // first bytes after the PID
    reg  [7:0] hold0, hold1;                // last two bytes: CRC16 until proven otherwise
    reg  [1:0] nheld;
    reg  [5:0] pl_idx;                      // payload bytes passed on so far

    wire       pl_stb  = is_byte && in_pkt && nheld == 2'd2;
    wire [7:0] pl_data = hold0;

    wire is_data = (pid == P_DATA0) || (pid == P_DATA1) || (pid == P_DATA2) || (pid == P_MDATA);
    wire is_tok  = (pid == P_OUT) || (pid == P_IN) || (pid == P_SETUP) || (pid == P_PING) || (pid == P_SOF);
    wire is_hsk  = (pid == P_ACK) || (pid == P_NAK) || (pid == P_STALL) || (pid == P_NYET);

    wire eop_err = ev_kind[0];
    wire tok_ok  = pid_ok && !eop_err && plen == 7'd2 && crc5 == 5'h06;
    wire spl_ok  = pid_ok && !eop_err && plen == 7'd3 && crc5 == 5'h06;
    wire dat_ok  = pid_ok && !eop_err && plen >= 7'd2 && crc16 == 16'hB001;
    wire hsk_ok  = pid_ok && !eop_err && plen == 7'd0;

    wire [6:0] tok_addr = b1[6:0];
    wire [3:0] tok_ep   = {b2[2:0], b1[7]};

    // ---------------------------------------------------------------- transaction context
    localparam [1:0] X_NONE = 2'd0, X_IN = 2'd1, X_SETUP = 2'd2, X_OUT = 2'd3;
    reg  [1:0] xk;                          // the token the next data packet belongs to
    reg  [6:0] x_addr;
    reg  [3:0] x_ep;
    reg        x_hit;                       // IN to a configured table endpoint
    reg  [2:0] x_slot;
    reg        x_ctl;                       // IN to the control transfer being followed

    // ---------------------------------------------------------------- endpoint table
    reg              t_valid  [0:N_EP-1];
    reg              t_tent   [0:N_EP-1];   // added by a data packet not yet proven good
    reg              t_cfg    [0:N_EP-1];
    reg        [1:0] t_kind   [0:N_EP-1];
    reg        [6:0] t_addr   [0:N_EP-1];
    reg        [3:0] t_ep     [0:N_EP-1];
    reg        [7:0] t_if     [0:N_EP-1];
    reg  [N_EP-1:0]  t_mp8;                 // wMaxPacketSize of 8 bytes or less
    reg        [2:0] mp_slot;               // the entry the endpoint descriptor going by made
    reg              mp_v;
    reg              t_tv     [0:N_EP-1];   // a report has been taken since configuration
    reg              t_tog    [0:N_EP-1];   // its data toggle
    reg  [N_EP-1:0]  t_part;                // last split packet on this entry was MDATA (a tail follows)

    genvar gi;
    generate
        for (gi = 0; gi < N_EP; gi = gi + 1) begin : g_tab
            assign ep_table[24*gi +: 24] = {t_valid[gi] && !t_tent[gi], t_cfg[gi], t_kind[gi],
                                            t_addr[gi], t_ep[gi], t_mp8[gi], t_if[gi]};
        end
    endgenerate

    // token lookup
    reg       lk_hit;
    reg [2:0] lk_slot;
    integer   k, k1, k2;
    always @* begin
        lk_hit  = 1'b0;
        lk_slot = 3'd0;
        for (k1 = N_EP - 1; k1 >= 0; k1 = k1 - 1)
            if (t_valid[k1] && !t_tent[k1] && t_cfg[k1] && t_addr[k1] == tok_addr && t_ep[k1] == tok_ep) begin
                lk_hit  = 1'b1;
                lk_slot = k1;
            end
    end

    // ---------------------------------------------------------------- control transfer
    localparam [1:0] C_NONE = 2'd0, C_CFG = 2'd1, C_RPT = 2'd2;
    reg  [1:0] c_mode;
    reg  [6:0] c_addr;
    reg  [7:0] c_if;
    reg        c_tog;                       // toggle the next data-stage packet must carry
    reg  [7:0] sbuf [0:7];                  // SETUP data being received

    // descriptor walker state (live) and the copy taken at the last good packet
    reg  [7:0] d_pos, d_len, d_type;
    reg  [7:0] d_ifn;
    reg        d_hid;
    reg  [7:0] d_sub;
    reg  [7:0] d_proto;
    reg  [7:0] d_epa;
    reg        d_dead;
    // report-descriptor item walker
    reg  [2:0] r_left;
    reg  [1:0] r_size;
    reg  [7:0] r_pfx;
    reg  [7:0] r_d0;
    reg        r_first;
    reg        r_hinz;
    reg  [7:0] r_page;
    reg  [7:0] r_usage;
    reg        r_uset;
    reg        r_done;
    reg  [1:0] r_kind;

    reg  [7:0] s_pos, s_len, s_type, s_ifn, s_sub, s_proto, s_epa;
    reg        s_hid, s_dead;
    reg  [2:0] s_left;
    reg  [1:0] s_size;
    reg  [7:0] s_pfx, s_d0, s_page, s_usage;
    reg        s_first, s_hinz, s_uset, s_done;
    reg  [1:0] s_kind;
    reg        r_applied;

    // where a new endpoint goes: an entry that already has it, else the first free one
    reg       ad_have;
    reg       ad_free;
    reg [2:0] ad_slot;
    always @* begin
        ad_have = 1'b0;
        ad_free = 1'b0;
        ad_slot = 3'd0;
        for (k2 = N_EP - 1; k2 >= 0; k2 = k2 - 1)
            if (!t_valid[k2]) begin
                ad_free = 1'b1;
                ad_slot = k2;
            end
        for (k2 = N_EP - 1; k2 >= 0; k2 = k2 - 1)
            if (t_valid[k2] && t_addr[k2] == c_addr && t_ep[k2] == d_epa[3:0])
                ad_have = 1'b1;
    end

    // the entry of the interface whose report descriptor is being read
    integer   k3;
    always @* begin
        rd_slot_ok = 1'b0;
        rd_slot    = 3'd0;
        for (k3 = N_EP - 1; k3 >= 0; k3 = k3 - 1)
            if (t_valid[k3] && !t_tent[k3] && t_addr[k3] == c_addr && t_if[k3] == c_if) begin
                rd_slot_ok = 1'b1;
                rd_slot    = k3;
            end
    end

    wire [1:0] boot_kind = (d_sub == 8'd1 && d_proto == 8'd1) ? K_KBD :
                           (d_sub == 8'd1 && d_proto == 8'd2) ? K_MOUSE : K_OTHER;

    // report-descriptor item, completed with the byte now arriving (or with no data)
    wire       r_item_now = (r_left == 3'd0) ? (pl_data[1:0] == 2'd0) : (r_left == 3'd1);
    wire [7:0] r_ipfx     = (r_left == 3'd0) ? pl_data : r_pfx;
    wire [7:0] r_id0      = (r_left == 3'd0) ? 8'd0 : (r_first ? pl_data : r_d0);
    wire       r_ihinz    = (r_left == 3'd0) ? 1'b0 : (r_hinz | (!r_first && pl_data != 8'd0));
    wire [7:0] r_ival     = r_ihinz ? 8'hFF : r_id0;

    // report latch staging
    reg  [7:0] shadow [0:RPT_BYTES-1];
    integer    q;

    // setup fields
    wire [7:0] s_bm  = sbuf[0];
    wire [7:0] s_req = sbuf[1];
    wire [7:0] s_vlo = sbuf[2];
    wire [7:0] s_vhi = sbuf[3];
    wire [7:0] s_ilo = sbuf[4];

    always @(posedge clk) begin
        rpt_byte <= 1'b0;
        rpt_end  <= 1'b0;

        if (rst || clear) begin
            in_pkt     <= 1'b0;
            xk         <= X_NONE;
            c_mode     <= C_NONE;
            for (k = 0; k < N_EP; k = k + 1) begin
                t_valid[k] <= 1'b0;
                t_tent[k]  <= 1'b0;
                t_cfg[k]   <= 1'b0;
                t_part[k]  <= 1'b0;
            end
            // the last report of a device that is gone must not be read as a live one
            mouse_len <= 7'd0;
            kbd_len   <= 7'd0;
            mouse_rpt <= {RPT_BYTES*8{1'b0}};
            kbd_rpt   <= {RPT_BYTES*8{1'b0}};
            mouse_slot <= 3'd0;
            kbd_slot  <= 3'd0;
            if (rst) begin
                n_pkt     <= 16'd0;
                n_bad     <= 8'd0;
                n_repeat  <= 8'd0;
                n_nak     <= 8'd0;
                mouse_cnt <= 16'd0;
                kbd_cnt   <= 16'd0;
            end
        end else begin
            // ---------------- bytes of the packet ----------------
            if (is_pid) begin
                in_pkt <= 1'b1;
                pid    <= ev_data[3:0];
                pid_ok <= ev_data[3:0] == ~ev_data[7:4];
                pdir   <= ev_dir;
                plen   <= 7'd0;
                crc5   <= 5'h1F;
                crc16  <= 16'hFFFF;
                nheld  <= 2'd0;
                pl_idx <= 6'd0;
            end
            if (is_byte && in_pkt) begin
                if (plen != 7'h7F) plen <= plen + 7'd1;
                crc5  <= crc5_byte(crc5, ev_data);
                crc16 <= crc16_byte(crc16, ev_data);
                if (plen == 7'd0) b1 <= ev_data;
                if (plen == 7'd1) b2 <= ev_data;
                if (plen == 7'd2) b3 <= ev_data;
                if (nheld == 2'd2) begin
                    hold0 <= hold1;
                    hold1 <= ev_data;
                    if (pl_idx != 6'd63) pl_idx <= pl_idx + 6'd1;
                end else begin
                    if (nheld == 2'd0) hold0 <= ev_data;
                    else               hold1 <= ev_data;
                    nheld <= nheld + 2'd1;
                end
            end

            // ---------------- payload consumers ----------------
            if (pl_stb && is_data) begin
                // SETUP data
                if (xk == X_SETUP && !pdir && pl_idx < 6'd8)
                    sbuf[pl_idx[2:0]] <= pl_data;

                // report stream
                if (xk == X_IN && pdir && x_hit && (pid == P_DATA0 || pid == P_DATA1)) begin
                    rpt_byte <= 1'b1;
                    rpt_data <= pl_data;
                    rpt_idx  <= pl_idx;
                    rpt_kind <= t_kind[x_slot];
                    rpt_slot <= x_slot;
                    if (pl_idx < RPT_BYTES)
                        shadow[pl_idx] <= pl_data;
                end

                // descriptors of the control transfer being followed
                if (xk == X_IN && pdir && x_ctl && c_mode == C_CFG && !d_dead) begin
                    if (d_pos == 8'd0) begin
                        d_len <= pl_data;
                        if (pl_data < 8'd2) d_dead <= 1'b1;
                    end
                    if (d_pos == 8'd1) begin
                        d_type <= pl_data;
                        if (pl_data == 8'd4) d_hid <= 1'b0;
                    end
                    if (d_type == 8'd4 && d_pos == 8'd2) d_ifn   <= pl_data;
                    if (d_type == 8'd4 && d_pos == 8'd5) d_hid   <= pl_data == 8'd3;
                    if (d_type == 8'd4 && d_pos == 8'd6) d_sub   <= pl_data;
                    if (d_type == 8'd4 && d_pos == 8'd7) d_proto <= pl_data;
                    if (d_type == 8'd5 && d_pos == 8'd2) d_epa   <= pl_data;
                    if (d_type == 8'd5 && d_pos == 8'd2) mp_v    <= 1'b0;
                    // wMaxPacketSize of the entry just made: bytes 4 and 5
                    if (d_type == 8'd5 && d_pos == 8'd4 && mp_v) t_mp8[mp_slot] <= pl_data <= 8'd8;
                    if (d_type == 8'd5 && d_pos == 8'd5 && mp_v && pl_data[2:0] != 3'd0)
                        t_mp8[mp_slot] <= 1'b0;
                    if (d_type == 8'd5 && d_pos == 8'd3 && d_hid && d_epa[7] &&
                        pl_data[1:0] == 2'b11 && !ad_have && ad_free) begin
                        // HID interrupt IN endpoint
                        t_valid[ad_slot] <= 1'b1;
                        t_tent[ad_slot]  <= 1'b1;
                        t_cfg[ad_slot]   <= 1'b0;
                        t_kind[ad_slot]  <= boot_kind;
                        t_addr[ad_slot]  <= c_addr;
                        t_ep[ad_slot]    <= d_epa[3:0];
                        t_if[ad_slot]    <= d_ifn;
                        t_tv[ad_slot]    <= 1'b0;
                        t_mp8[ad_slot]   <= 1'b0;
                        mp_slot          <= ad_slot;
                        mp_v             <= 1'b1;
                    end
                    d_pos <= (d_pos + 8'd1 == d_len && d_pos != 8'd0) ? 8'd0 : d_pos + 8'd1;
                end

                if (xk == X_IN && pdir && x_ctl && c_mode == C_RPT && !r_done) begin
                    if (r_left == 3'd0) begin
                        r_pfx   <= pl_data;
                        r_size  <= pl_data[1:0];
                        r_left  <= (pl_data[1:0] == 2'd3) ? 3'd4 : {1'b0, pl_data[1:0]};
                        r_first <= 1'b1;
                        r_hinz  <= 1'b0;
                    end else begin
                        r_left  <= r_left - 3'd1;
                        r_first <= 1'b0;
                        if (r_first) r_d0 <= pl_data;
                        else if (pl_data != 8'd0) r_hinz <= 1'b1;
                    end
                    if (r_item_now) begin
                        case (r_ipfx[7:2])
                            6'b000001: r_page <= r_ival;                    // Usage Page
                            6'b000010: if (!r_uset) begin                   // Usage
                                           r_usage <= r_ival;
                                           r_uset  <= 1'b1;
                                       end
                            6'b101000: begin                                // Collection
                                if (r_id0 == 8'd1 && !r_ihinz) begin        // Application
                                    r_done <= 1'b1;
                                    r_kind <= (r_page == 8'd1 && r_usage == 8'd2) ? K_MOUSE :
                                              (r_page == 8'd1 && r_usage == 8'd6) ? K_KBD : K_OTHER;
                                end
                                r_uset <= 1'b0;
                            end
                            6'b100000, 6'b100100, 6'b101100, 6'b110000:    // other main items
                                r_uset <= 1'b0;
                            default: ;
                        endcase
                    end
                end
            end

            // An interface is a keyboard or a mouse by its boot protocol, or by the first
            // application collection of its report descriptor.  If it is neither, but a
            // keyboard or mouse report was found further in (behind a consumer-control
            // report, say), it is one too.  The end-of-packet code below comes later in
            // this block, so what it decides for the same entry wins.
            if (rd_has_m || rd_has_k)
                for (k = 0; k < N_EP; k = k + 1)
                    if (t_valid[k] && t_addr[k] == c_addr && t_if[k] == c_if && t_kind[k] == K_OTHER)
                        t_kind[k] <= rd_has_m ? K_MOUSE : K_KBD;

            // ---------------- end of packet ----------------
            if (is_eop && in_pkt) begin
                in_pkt <= 1'b0;
                if (n_pkt != 16'hFFFF) n_pkt <= n_pkt + 16'd1;
                if (is_tok) begin
                    if (tok_ok) begin
                        x_addr <= tok_addr;
                        x_ep   <= tok_ep;
                        x_hit  <= lk_hit;
                        x_slot <= lk_slot;
                        x_ctl  <= tok_ep == 4'd0 && tok_addr == c_addr && c_mode != C_NONE;
                        case (pid)
                            P_IN:    xk <= X_IN;
                            P_SETUP: xk <= X_SETUP;
                            P_OUT:   xk <= X_OUT;
                            default: xk <= X_NONE;          // SOF, PING
                        endcase
                    end else begin
                        xk <= X_NONE;
                    end
                end else if (pid == P_SPLIT) begin
                    // the IN/OUT/SETUP token that follows names the device; the data of a
                    // complete-split comes back after it like any other IN data
                    xk <= X_NONE;
                end else if (is_data) begin
                    xk <= X_NONE;
                    // first piece of a split report: a DATA tail follows, do not latch it
                    if (xk == X_IN && pdir && x_hit && pid == P_MDATA && dat_ok)
                        t_part[x_slot] <= 1'b1;
                    // SETUP: follow the request
                    if (xk == X_SETUP && !pdir && dat_ok && plen == 7'd10 && pid == P_DATA0) begin
                        // A SETUP to the device being followed ends its control context;
                        // a SETUP to any other address leaves the context alone.  c_addr
                        // and c_tog are set only where a new followed transfer begins.
                        if (x_addr == c_addr) c_mode <= C_NONE;
                        if (s_bm == 8'h00 && s_req == 8'd5) begin               // SET_ADDRESS
                            for (k = 0; k < N_EP; k = k + 1)
                                if (t_addr[k] == s_vlo[6:0]) t_valid[k] <= 1'b0;
                        end
                        if (s_bm == 8'h00 && s_req == 8'd9) begin               // SET_CONFIGURATION
                            for (k = 0; k < N_EP; k = k + 1)
                                if (t_addr[k] == x_addr) begin
                                    t_cfg[k] <= s_vlo != 8'd0;
                                    t_tv[k]  <= 1'b0;
                                end
                        end
                        if ((s_bm == 8'h02 && s_req == 8'd1) ||                 // CLEAR_FEATURE(ep)
                            (s_bm == 8'h01 && s_req == 8'd11)) begin            // SET_INTERFACE
                            for (k = 0; k < N_EP; k = k + 1)
                                if (t_addr[k] == x_addr) t_tv[k] <= 1'b0;
                        end
                        if (s_bm == 8'h80 && s_req == 8'd6 && s_vhi == 8'd2) begin   // config descriptor
                            c_mode <= C_CFG;
                            c_addr <= x_addr;
                            c_tog  <= 1'b1;
                            d_pos <= 8'd0;  d_len <= 8'd0;  d_type <= 8'd0;  d_hid <= 1'b0;
                            d_dead <= 1'b0;
                            s_pos <= 8'd0;  s_len <= 8'd0;  s_type <= 8'd0;  s_hid <= 1'b0;
                            s_dead <= 1'b0;
                        end
                        if (s_bm == 8'h81 && s_req == 8'd6 && s_vhi == 8'h22) begin  // HID report descriptor
                            c_mode <= C_RPT;
                            c_addr <= x_addr;
                            c_tog  <= 1'b1;
                            c_if   <= s_ilo;
                            r_left <= 3'd0;  r_uset <= 1'b0;  r_done <= 1'b0;  r_page <= 8'd0;
                            s_left <= 3'd0;  s_uset <= 1'b0;  s_done <= 1'b0;  s_page <= 8'd0;
                            r_applied <= 1'b0;
                        end
                    end

                    // control data stage: keep what this packet did, or undo it
                    if (xk == X_IN && pdir && x_ctl) begin
                        if (dat_ok && pid[3] == c_tog && (pid == P_DATA0 || pid == P_DATA1)) begin
                            c_tog <= ~c_tog;
                            s_pos <= d_pos;  s_len <= d_len;  s_type <= d_type;  s_ifn <= d_ifn;
                            s_hid <= d_hid;  s_sub <= d_sub;  s_proto <= d_proto;  s_epa <= d_epa;
                            s_dead <= d_dead;
                            s_left <= r_left;  s_size <= r_size;  s_pfx <= r_pfx;  s_d0 <= r_d0;
                            s_first <= r_first;  s_hinz <= r_hinz;  s_page <= r_page;
                            s_usage <= r_usage;  s_uset <= r_uset;  s_done <= r_done;  s_kind <= r_kind;
                            for (k = 0; k < N_EP; k = k + 1) begin
                                t_tent[k] <= 1'b0;
                                if (c_mode == C_RPT && r_done && !r_applied && t_valid[k] &&
                                    t_addr[k] == c_addr && t_if[k] == c_if && t_kind[k] == K_OTHER)
                                    t_kind[k] <= r_kind;
                            end
                            if (c_mode == C_RPT && r_done) r_applied <= 1'b1;
                        end else begin
                            d_pos <= s_pos;  d_len <= s_len;  d_type <= s_type;  d_ifn <= s_ifn;
                            d_hid <= s_hid;  d_sub <= s_sub;  d_proto <= s_proto;  d_epa <= s_epa;
                            d_dead <= s_dead;
                            r_left <= s_left;  r_size <= s_size;  r_pfx <= s_pfx;  r_d0 <= s_d0;
                            r_first <= s_first;  r_hinz <= s_hinz;  r_page <= s_page;
                            r_usage <= s_usage;  r_uset <= s_uset;  r_done <= s_done;  r_kind <= s_kind;
                            for (k = 0; k < N_EP; k = k + 1)
                                if (t_tent[k]) begin
                                    t_valid[k] <= 1'b0;
                                    t_tent[k]  <= 1'b0;
                                end
                        end
                    end

                    // report
                    if (xk == X_IN && pdir && x_hit && (pid == P_DATA0 || pid == P_DATA1)) begin
                        rpt_end <= 1'b1;
                        rpt_len <= plen - 7'd2;
                        if (dat_ok && (!t_tv[x_slot] || t_tog[x_slot] != pid[3])) begin
                            rpt_ok <= 1'b1;
                            t_tv[x_slot]  <= 1'b1;
                            t_tog[x_slot] <= pid[3];
                            // the tail of a split report is not a report on its own
                            if (!t_part[x_slot]) begin
                                if (t_kind[x_slot] == K_MOUSE) begin
                                    for (q = 0; q < RPT_BYTES; q = q + 1)
                                        mouse_rpt[8*q +: 8] <= (q < plen - 7'd2) ? shadow[q] : 8'd0;
                                    mouse_len  <= plen - 7'd2;
                                    mouse_slot <= x_slot;
                                    mouse_cnt  <= mouse_cnt + 16'd1;
                                end
                                if (t_kind[x_slot] == K_KBD) begin
                                    for (q = 0; q < RPT_BYTES; q = q + 1)
                                        kbd_rpt[8*q +: 8] <= (q < plen - 7'd2) ? shadow[q] : 8'd0;
                                    kbd_len  <= plen - 7'd2;
                                    kbd_slot <= x_slot;
                                    kbd_cnt  <= kbd_cnt + 16'd1;
                                end
                            end
                        end else begin
                            rpt_ok <= 1'b0;
                            if (dat_ok && n_repeat != 8'hFF) n_repeat <= n_repeat + 8'd1;
                        end
                        // a whole DATA0/1 report closes any split in progress
                        if (dat_ok) t_part[x_slot] <= 1'b0;
                    end
                end else begin
                    // handshake (or anything else) closes the transaction
                    if (xk == X_IN && pdir && x_hit && pid == P_NAK && hsk_ok && n_nak != 8'h7F)
                        n_nak <= n_nak + 8'd1;
                    xk <= X_NONE;
                end

                if ((is_tok && !tok_ok) || (pid == P_SPLIT && !spl_ok) || (is_data && !dat_ok) ||
                    (is_hsk && !hsk_ok) || !pid_ok || eop_err) begin
                    if (n_bad != 8'hFF) n_bad <= n_bad + 8'd1;
                end
            end
        end
    end

    // The report descriptor stream.  Same conditions as the walker and the "control data
    // stage" above, so hid_desc_fields keeps and undoes exactly what this module does.
    wire eop_data  = is_eop && in_pkt && !is_tok && pid != P_SPLIT && is_data;
    wire rd_in     = xk == X_IN && pdir && x_ctl && c_mode == C_RPT;
    wire rd_good   = dat_ok && pid[3] == c_tog && (pid == P_DATA0 || pid == P_DATA1);
    assign rd_start  = !clear && eop_data && xk == X_SETUP && !pdir && dat_ok && plen == 7'd10 &&
                       pid == P_DATA0 && s_bm == 8'h81 && s_req == 8'd6 && s_vhi == 8'h22;
    assign rd_byte   = !clear && pl_stb && is_data && rd_in;
    assign rd_data   = pl_data;
    assign rd_commit = !clear && eop_data && rd_in && rd_good;
    assign rd_undo   = !clear && eop_data && rd_in && !rd_good;
endmodule

// -------------------------------------------------------------------------------------
// Sniffer: both speeds' packets into one stream for usb_parser.
// -------------------------------------------------------------------------------------
module usb_sniffer #(
    parameter integer FAST_MULT = 4,
    parameter integer N_EP      = 8,
    parameter integer RPT_BYTES = 16
) (
    input  wire        clk60,
    input  wire        rst60,
    input  wire        clk_fast,
    input  wire        rst_fast,

    input  wire        rep_en,              // clk60: full/low-speed repeater running
    input  wire        ls_mode,             // clk60: low-speed device
    input  wire        hs_en,               // clk60: high-speed relay running
    input  wire        forget,              // clk60: device gone or being reset

    // full/low speed: the repeater's outputs (clk_fast)
    input  wire        d_ser_en,            // driving the device side: host -> device
    input  wire        d_ser_dat,
    input  wire        d_ser_se0,
    input  wire        h_ser_en,            // driving the host side: device -> host
    input  wire        h_ser_dat,
    input  wire        h_ser_se0,

    // high speed: what each PHY receives (clk60, the pins in the current cycle)
    input  wire        h_rxn_sop,
    input  wire        h_rxn_valid,
    input  wire [7:0]  h_rxn_data,
    input  wire        h_rxn_eop,
    input  wire        h_rxn_err,
    input  wire        d_rxn_sop,
    input  wire        d_rxn_valid,
    input  wire [7:0]  d_rxn_data,
    input  wire        d_rxn_eop,
    input  wire        d_rxn_err,

    output wire        rpt_byte,
    output wire [7:0]  rpt_data,
    output wire [5:0]  rpt_idx,
    output wire [1:0]  rpt_kind,
    output wire [2:0]  rpt_slot,
    output wire        rpt_end,
    output wire        rpt_ok,
    output wire [6:0]  rpt_len,
    output wire [RPT_BYTES*8-1:0] mouse_rpt,
    output wire [6:0]  mouse_len,
    output wire [15:0] mouse_cnt,
    output wire [2:0]  mouse_slot,
    output wire [RPT_BYTES*8-1:0] kbd_rpt,
    output wire [6:0]  kbd_len,
    output wire [15:0] kbd_cnt,
    output wire [2:0]  kbd_slot,
    output wire [24*N_EP-1:0] ep_table,
    output wire [15:0] n_pkt,
    output wire [7:0]  n_bad,
    output wire [7:0]  n_repeat,
    output wire [7:0]  n_nak,
    output wire        fifo_ovf,

    // mouse report layout read from the HID report descriptor, see hid_desc.v.
    // mouse_map = {unsup, wh_w[4:0], wh_off[5:0], y_w[4:0], y_off[5:0], x_w[4:0],
    //              x_off[5:0], btn_n[4:0], btn_off[5:0], id[7:0], known}
    output wire        desc_valid,          // strobe: mouse_map was (re)written
    output wire [53:0] mouse_map,
    output wire [6:0]  pan_map,             // {byte[5:0], present}: horizontal scroll field
    // keyboard report layout, same source.
    // kbd_map = {bm_n[7:0], bm_first[7:0], bm_off[5:0], n_keys[3:0], keys_off[5:0],
    //            mod_off[5:0], mod_ok, id[7:0], known}
    output wire        desc_k_valid,        // strobe: kbd_map was (re)written
    output wire [47:0] kbd_map,
    // Both are the layouts of the endpoint-table entries input is being added to:
    input  wire [2:0]  sel_m_slot,          // the mouse's
    input  wire [2:0]  sel_k_slot           // the keyboard's
);
    // ---- full / low speed ----
    reg [1:0] en_s, ls_s;
    reg       t_on, t_dat, t_se0, t_dir;
    always @(posedge clk_fast) begin
        en_s  <= {en_s[0], rep_en};
        ls_s  <= {ls_s[0], ls_mode};
        t_on  <= en_s[1] && (d_ser_en || h_ser_en);
        t_dat <= d_ser_en ? d_ser_dat : h_ser_dat;
        t_se0 <= d_ser_en ? d_ser_se0 : h_ser_se0;
        t_dir <= !d_ser_en;
    end

    wire       f_stb, f_dir;
    wire [1:0] f_kind;
    wire [7:0] f_data;
    // The receiver itself runs on clk60: five samples per full-speed bit, forty per
    // low-speed bit.  (It was on clk_fast, where it did not make 240 MHz.)  The burst
    // is picked up on clk_fast above and carried over through two more registers.
    reg [1:0] u_on, u_dat, u_se0, u_dir, u_ls;
    always @(posedge clk60) begin
        u_on  <= {u_on[0],  t_on};
        u_dat <= {u_dat[0], t_dat};
        u_se0 <= {u_se0[0], t_se0};
        u_dir <= {u_dir[0], t_dir};
        u_ls  <= {u_ls[0],  ls_mode};
    end
    fsls_rx #(.FAST_MULT(1)) u_rx (
        .clk(clk60), .rst(rst60), .ls(u_ls[1]),
        .on(u_on[1]), .dat(u_dat[1]), .se0(u_se0[1]), .dir(u_dir[1]),
        .ev_stb(f_stb), .ev_kind(f_kind), .ev_dir(f_dir), .ev_data(f_data),
        .bit_stb(), .bit_val(), .bit_end()
    );

    wire        q_valid;
    wire [10:0] q_data;
    usb_evfifo #(.W(11)) u_fifo (
        .wclk(clk60), .wrst(rst60), .wr(f_stb), .wdata({f_dir, f_kind, f_data}), .ovf(fifo_ovf),
        .rclk(clk60), .rrst(rst60), .rvalid(q_valid), .rdata(q_data)
    );

    // ---- high speed: register the PHY pins' meaning, follow one source at a time ----
    reg        hs_on;
    reg        a_sop, a_val, a_eop, a_err, b_sop, b_val, b_eop, b_err;
    reg  [7:0] a_dat, b_dat;
    reg        src;                         // 0 host-side PHY, 1 device-side PHY
    reg        busy, perr;
    always @(posedge clk60) begin
        hs_on <= hs_en;
        a_sop <= h_rxn_sop;  a_val <= h_rxn_valid;  a_eop <= h_rxn_eop;  a_err <= h_rxn_err;
        a_dat <= h_rxn_data;
        b_sop <= d_rxn_sop;  b_val <= d_rxn_valid;  b_eop <= d_rxn_eop;  b_err <= d_rxn_err;
        b_dat <= d_rxn_data;
    end

    wire       s_sop = src ? b_sop : a_sop;
    wire       s_val = src ? b_val : a_val;
    wire       s_eop = src ? b_eop : a_eop;
    wire       s_err = src ? b_err : a_err;
    wire [7:0] s_dat = src ? b_dat : a_dat;

    reg        h_stb;
    reg  [1:0] h_kind;
    reg        h_dir;
    reg  [7:0] h_data;
    always @(posedge clk60) begin
        h_stb <= 1'b0;
        if (rst60 || !hs_on) begin
            busy <= 1'b0;
            perr <= 1'b0;
            src  <= 1'b0;
        end else if (!busy) begin
            if (a_sop || b_sop) begin
                busy   <= 1'b1;
                perr   <= 1'b0;
                src    <= !a_sop;
                h_stb  <= 1'b1;
                h_kind <= 2'd1;
                h_dir  <= !a_sop;
                h_data <= a_sop ? a_dat : b_dat;
            end
        end else begin
            if (s_err) perr <= 1'b1;
            if (s_val) begin
                h_stb  <= 1'b1;
                h_kind <= 2'd0;
                h_data <= s_dat;
            end else if (s_eop) begin
                busy   <= 1'b0;
                h_stb  <= 1'b1;
                h_kind <= (perr || s_err) ? 2'd3 : 2'd2;
            end
        end
    end

    // ---- one stream ----
    // Through a register: the FIFO's read and the choice between the two sources end
    // here, and the parser starts from flip-flops.
    reg        e_stb;
    reg  [1:0] e_kind;
    reg        e_dir;
    reg  [7:0] e_data;
    always @(posedge clk60) begin
        e_stb  <= !rst60 && (h_stb | q_valid);
        e_kind <= h_stb ? h_kind : q_data[9:8];
        e_dir  <= h_stb ? h_dir  : q_data[10];
        e_data <= h_stb ? h_data : q_data[7:0];
    end

    // The report-descriptor stream goes to hid_desc_fields through a register too: the
    // parser decides "this packet was good" at the end of the packet (CRC, data toggle),
    // and hid_desc_fields then copies its whole working state.  All five signals are
    // delayed by the same clock, so their order is unchanged.
    wire       p_rd_start, p_rd_byte, p_rd_commit, p_rd_undo;
    wire [7:0] p_rd_data;
    reg        rd_start, rd_byte, rd_commit, rd_undo;
    reg  [7:0] rd_data;
    always @(posedge clk60) begin
        rd_data <= p_rd_data;
        if (rst60) {rd_start, rd_byte, rd_commit, rd_undo} <= 4'd0;
        else       {rd_start, rd_byte, rd_commit, rd_undo} <= {p_rd_start, p_rd_byte, p_rd_commit, p_rd_undo};
    end
    // what the report descriptor being read holds, and the entry it belongs to
    wire        dm_stb, dk_stb;
    wire [53:0] dm_map;
    wire [6:0]  dm_pan;
    wire [47:0] dk_map;
    wire [2:0]  rd_slot;
    wire        rd_slot_ok;
    usb_parser #(.N_EP(N_EP), .RPT_BYTES(RPT_BYTES)) u_parser (
        .clk(clk60), .rst(rst60), .clear(forget),
        .ev_stb(e_stb), .ev_kind(e_kind), .ev_dir(e_dir), .ev_data(e_data),
        .rpt_byte(rpt_byte), .rpt_data(rpt_data), .rpt_idx(rpt_idx), .rpt_kind(rpt_kind),
        .rpt_slot(rpt_slot), .rpt_end(rpt_end), .rpt_ok(rpt_ok), .rpt_len(rpt_len),
        .mouse_rpt(mouse_rpt), .mouse_len(mouse_len), .mouse_cnt(mouse_cnt), .mouse_slot(mouse_slot),
        .kbd_rpt(kbd_rpt), .kbd_len(kbd_len), .kbd_cnt(kbd_cnt), .kbd_slot(kbd_slot),
        .ep_table(ep_table),
        .n_pkt(n_pkt), .n_bad(n_bad), .n_repeat(n_repeat), .n_nak(n_nak),
        .rd_start(p_rd_start), .rd_byte(p_rd_byte), .rd_data(p_rd_data),
        .rd_commit(p_rd_commit), .rd_undo(p_rd_undo),
        .rd_slot(rd_slot), .rd_slot_ok(rd_slot_ok), .rd_has_m(dm_stb), .rd_has_k(dk_stb)
    );

    hid_desc_fields u_desc (
        .clk(clk60), .rst(rst60), .clear(forget),
        .rd_start(rd_start), .rd_byte(rd_byte), .rd_data(rd_data),
        .rd_commit(rd_commit), .rd_undo(rd_undo),
        .desc_valid(dm_stb), .desc_known(dm_map[0]), .desc_m_unsup(dm_map[53]),
        .desc_m_id(dm_map[8:1]),
        .desc_m_btn_off(dm_map[14:9]),  .desc_m_btn_n(dm_map[19:15]),
        .desc_m_x_off(dm_map[25:20]),   .desc_m_x_w(dm_map[30:26]),
        .desc_m_y_off(dm_map[36:31]),   .desc_m_y_w(dm_map[41:37]),
        .desc_m_wh_off(dm_map[47:42]),  .desc_m_wh_w(dm_map[52:48]),
        .desc_m_pan_ok(dm_pan[0]),      .desc_m_pan_off(dm_pan[6:1]),
        .desc_k_known(dk_map[0]),
        .desc_k_valid(dk_stb), .desc_k_id(dk_map[8:1]), .desc_k_mod_ok(dk_map[9]),
        .desc_k_mod_off(dk_map[15:10]), .desc_k_keys_off(dk_map[21:16]), .desc_k_n_keys(dk_map[25:22]),
        .desc_k_bm_off(dk_map[31:26]), .desc_k_bm_first(dk_map[39:32]), .desc_k_bm_n(dk_map[47:40])
    );

    // ---- one layout per endpoint-table entry ----
    // hid_desc_fields reads one report descriptor at a time.  What it finds is kept for
    // the entry of the interface that descriptor belongs to, so two keyboards, the two
    // keyboard interfaces of one keyboard, or two mice each keep their own layout.
    // mouse_map / kbd_map are the layouts of the entries input is being added to
    // (sel_m_slot, sel_k_slot), all zero ("not known") for an entry whose descriptor had
    // no such report.  desc_valid / desc_k_valid pulse when they change, also when
    // another entry is chosen.
    reg  [60:0] lay_m [0:N_EP-1];           // {pan_map, mouse_map}
    reg  [47:0] lay_k [0:N_EP-1];
    reg  [N_EP-1:0] lay_m_ok, lay_k_ok;
    reg  [60:0] m_rd, m_out;
    reg  [47:0] k_rd, k_out;
    reg         m_rd_ok, k_rd_ok, m_stb, k_stb;
    wire [60:0] m_new = m_rd_ok ? m_rd : 61'd0;
    wire [47:0] k_new = k_rd_ok ? k_rd : 48'd0;
    integer     li;
    always @(posedge clk60) begin
        if (dm_stb && rd_slot_ok) lay_m[rd_slot] <= {dm_pan, dm_map};
        if (dk_stb && rd_slot_ok) lay_k[rd_slot] <= dk_map;
        m_rd <= lay_m[sel_m_slot];
        k_rd <= lay_k[sel_k_slot];
        if (rst60) begin
            lay_m_ok <= {N_EP{1'b0}};  lay_k_ok <= {N_EP{1'b0}};
            m_rd_ok <= 1'b0;  k_rd_ok <= 1'b0;
            m_out <= 61'd0;  k_out <= 48'd0;
            m_stb <= 1'b0;  k_stb <= 1'b0;
        end else begin
            m_rd_ok <= lay_m_ok[sel_m_slot];
            k_rd_ok <= lay_k_ok[sel_k_slot];
            m_out   <= m_new;
            k_out   <= k_new;
            m_stb   <= m_new != m_out;
            k_stb   <= k_new != k_out;
            for (li = 0; li < N_EP; li = li + 1) begin
                if (dm_stb && rd_slot_ok && rd_slot == li) lay_m_ok[li] <= 1'b1;
                if (dk_stb && rd_slot_ok && rd_slot == li) lay_k_ok[li] <= 1'b1;
                // an entry that is gone, or being filled in again, has no layout
                if (!ep_table[24*li + 23]) begin
                    lay_m_ok[li] <= 1'b0;
                    lay_k_ok[li] <= 1'b0;
                end
            end
        end
    end
    assign desc_valid          = m_stb;
    assign {pan_map, mouse_map} = m_out;
    assign desc_k_valid        = k_stb;
    assign kbd_map             = k_out;
endmodule

`default_nettype wire
