`timescale 1ns/1ps

// CDC-ACM endpoint engine for the full-speed debug device.
//
// Handles the two bulk endpoints of the data interface (EP1 OUT, EP2 IN) and
// the interrupt notification endpoint (EP3 IN) of the communication
// interface.  The control interface's class requests are handled by
// usb_debug_ep0; this module only owns the data path.
//
//   EP1 OUT: host -> device.  Received bytes are streamed in by usb_fs_rx as
//            they arrive and staged into the command FIFO (OUT_DEPTH bytes,
//            block RAM).  A two-byte skid holds the trailing CRC16 so only
//            payload bytes are stored; the host is ACKed (and the bytes
//            committed) only after the packet CRC and DATA toggle check out.
//            A packet is taken whenever a whole one still fits, so the reader
//            can be several packets behind the host: a reader that waits
//            between commands (timed steps) always finds its next command
//            already here, instead of waiting for the host to send it once the
//            FIFO has run empty.  Payloads are exposed on the
//            rx_valid/rx_data/rx_ready byte stream.
//   EP2 IN : device -> host.  Bytes are pushed through tx_valid/tx_data
//            while tx_ready is high and drained from an event FIFO (128
//            bytes in the debug-device build, three maximum MAKCU frames).
//            NAK when empty, ZLP after a transfer that ends on a 64-byte
//            boundary.
//   EP3 IN : notification endpoint.  There is no serial-state event source
//            yet, so it NAKs; it is a valid endpoint (never STALL) unless the
//            host halts it.
//
// Per-endpoint DATA0/DATA1 toggles, STALL on halted/invalid endpoints and
// CLEAR_FEATURE(HALT) (which resets the toggle) are implemented here.  The
// CDC engine has its own usb_fs_tx; the board top gives endpoint 0 priority
// when muxing the two transmitters onto the serial PHY pins.
module usb_cdc_acm #(
    parameter integer MAX_BYTES = 66,
    parameter integer OUT_DEPTH = 1024,
    parameter integer IN_DEPTH  = 256,
    parameter integer IN_AW     = $clog2(IN_DEPTH),
    parameter integer CLKS_PER_BIT = 5
) (
    input  wire                    clk,
    input  wire                    reset_n,
    input  wire                    bus_reset,
    input  wire                    configured,
    // Shared receiver (already demultiplexed to this block)
    input  wire [7:0]              rx_pid,
    input  wire [MAX_BYTES*8-1:0]  rx_data,
    input  wire                    rx_end,
    input  wire                    rx_pid_ok,
    input  wire                    rx_crc_ok,
    // Payload bytes as they arrive from the receiver
    input  wire                    pkt_byte_valid,
    input  wire [7:0]              pkt_byte,
    // PHY serial transmit (second transmitter, muxed with endpoint 0)
    output wire [2:0]              serial_tx,
    output wire                    tx_busy,
    // Byte-stream port to the protocol core
    output wire                    rx_valid,
    output wire [7:0]              rx_data_out,
    input  wire                    rx_ready,
    input  wire                    tx_valid,
    input  wire [7:0]              tx_data_in,
    output wire                    tx_ready,
    // Endpoint halt control from endpoint 0
    input  wire                    ep_halt_set,
    input  wire                    ep_halt_clr,
    input  wire [3:0]              ep_halt_addr,
    // Instrumentation
    output reg  [15:0]             out_packets,
    output reg  [15:0]             in_packets,
    output reg  [15:0]             nak_count,
    output reg  [15:0]             stall_count
);
    localparam [3:0] PID_OUT   = 4'h1, PID_IN    = 4'h9, PID_SETUP = 4'hd;
    localparam [3:0] PID_DATA0 = 4'h3, PID_DATA1 = 4'hb;
    localparam [3:0] PID_ACK   = 4'h2, PID_NAK   = 4'ha, PID_STALL = 4'he;
    localparam [1:0] KIND_DATA = 1, KIND_HANDSHAKE = 2;

    localparam integer OUT_AW = $clog2(OUT_DEPTH);
    localparam [6:0] EP_MAX_PACKET = 7'd64;

    // ------------------------------------------------------------------
    // FIFOs.  out_wr is the committed write pointer visible to the reader;
    // out_stage is the staging pointer for the packet being received.
    // ------------------------------------------------------------------
    reg [7:0] out_mem [0:OUT_DEPTH-1];
    reg [OUT_AW:0] out_wr, out_stage, out_rd;
    wire [OUT_AW:0] out_count = out_wr - out_rd;

    reg [7:0] in_mem [0:IN_DEPTH-1];
    reg [IN_AW:0] in_wr, in_rd;
    wire [IN_AW:0] in_count = in_wr - in_rd;

    // Reading: the block RAM's own registered read (out_a), then a head register
    // (out_h) that the reader sees.  The RAM's output is slow to appear after the clock,
    // so nothing but out_h hangs on it; and neither the fetch nor the load depends on
    // rx_ready, so the reader's logic reaches no further in here than out_h_v.  That
    // costs a clock or two per byte, which is nothing next to the 4 us a byte takes to
    // arrive.  A byte is only fetched once committed, long after it was written.
    reg  [7:0] out_a, out_h;
    reg        out_a_v, out_h_v;
    wire       out_fetch = (out_count != 0) && !out_a_v;
    wire       out_load  = out_a_v && !out_h_v;
    always @(posedge clk) begin
        if (out_fetch) out_a <= out_mem[out_rd[OUT_AW-1:0]];
        if (out_load)  out_h <= out_a;
    end

    assign rx_valid    = out_h_v;
    assign rx_data_out = out_h;
    assign tx_ready    = (in_count != IN_DEPTH);

    // ------------------------------------------------------------------
    // Transmitter
    // ------------------------------------------------------------------
    reg        tx_start;
    reg [1:0]  tx_kind;
    reg [3:0]  tx_pid;
    reg [10:0] tx_fields;
    reg [6:0]  tx_len;
    reg [IN_AW-1:0] tx_offset;
    wire [6:0] tx_data_addr;
    wire [7:0] tx_data_byte;

    assign tx_data_byte = in_mem[({1'b0, tx_offset} + tx_data_addr) &
                                 (IN_DEPTH-1)];

    usb_fs_tx #(
        .CLKS_PER_BIT     (CLKS_PER_BIT),
        .START_DELAY_CLKS (4*CLKS_PER_BIT)
    ) tx (
        .clk          (clk),
        .reset_n      (reset_n),
        .start        (tx_start),
        .kind         (tx_kind),
        .pid          (tx_pid),
        .token_fields (tx_fields),
        .data_len     (tx_len),
        .data_addr    (tx_data_addr),
        .data_byte    (tx_data_byte),
        .busy         (tx_busy),
        .done         (),
        .serial_tx    (serial_tx)
    );

    // ------------------------------------------------------------------
    // Packet decoding
    // ------------------------------------------------------------------
    wire [3:0] pid_n = rx_pid[3:0];
    wire is_token = (pid_n == PID_OUT) || (pid_n == PID_IN) || (pid_n == PID_SETUP);
    wire is_data  = (pid_n == PID_DATA0) || (pid_n == PID_DATA1);

    wire [7:0] tok_lo = rx_data[7:0];
    wire [7:0] tok_hi = rx_data[15:8];
    wire [3:0] tok_ep = {tok_hi[2:0], tok_lo[7]};

    // ------------------------------------------------------------------
    // Endpoint state
    // ------------------------------------------------------------------
    reg out_pending, out_stall, out_full;
    // Two-byte skid: the last two streamed bytes of a DATA packet are CRC16.
    reg [7:0] skid0, skid1;
    reg [1:0] skid_cnt;

    reg in_ack_wait;
    reg [6:0] in_tx_len;
    reg in_toggle, out_toggle;
    reg zlp_pending;

    reg halt1, halt2, halt3;

    reg configured_d;
    wire cfg_rise = configured && !configured_d;
    wire ep_reset = bus_reset || cfg_rise;

    always @(posedge clk) begin
        if (!reset_n) begin
            out_wr <= 0;  out_stage <= 0;  out_rd <= 0;
            out_a_v <= 1'b0;  out_h_v <= 1'b0;
            in_wr  <= 0;  in_rd  <= 0;
            out_pending <= 1'b0;
            out_stall   <= 1'b0;
            out_full    <= 1'b0;
            skid0 <= 0;  skid1 <= 0;  skid_cnt <= 0;
            in_ack_wait <= 1'b0;
            in_tx_len   <= 7'd0;
            in_toggle   <= 1'b0;
            out_toggle  <= 1'b0;
            zlp_pending <= 1'b0;
            halt1 <= 1'b0; halt2 <= 1'b0; halt3 <= 1'b0;
            configured_d <= 1'b0;
            tx_start  <= 1'b0;
            tx_kind   <= 2'b0;
            tx_pid    <= 4'b0;
            tx_fields <= 11'b0;
            tx_len    <= 7'b0;
            tx_offset <= 0;
            out_packets <= 0;
            in_packets  <= 0;
            nak_count   <= 0;
            stall_count <= 0;
        end else begin
            configured_d <= configured;
            tx_start <= 1'b0;

            if (ep_reset) begin
                out_wr <= 0;  out_stage <= 0;  out_rd <= 0;
                out_a_v <= 1'b0;  out_h_v <= 1'b0;
                in_wr  <= 0;  in_rd  <= 0;
                out_pending <= 1'b0;
                out_stall   <= 1'b0;
                out_full    <= 1'b0;
                skid0 <= 0;  skid1 <= 0;  skid_cnt <= 0;
                in_ack_wait <= 1'b0;
                in_tx_len   <= 7'd0;
                in_toggle   <= 1'b0;
                out_toggle  <= 1'b0;
                zlp_pending <= 1'b0;
                halt1 <= 1'b0; halt2 <= 1'b0; halt3 <= 1'b0;
            end else begin
                // --------------------------------------------------
                // Byte-stream FIFO ports
                // --------------------------------------------------
                if (tx_valid && tx_ready) begin
                    in_mem[in_wr[IN_AW-1:0]] <= tx_data_in;
                    in_wr <= in_wr + 1'b1;
                end

                if (out_fetch)
                    out_rd <= out_rd + 1'b1;
                out_a_v <= out_fetch || (out_a_v && !out_load);
                out_h_v <= out_load  || (out_h_v && !rx_ready);

                // --------------------------------------------------
                // Stream a received OUT payload into the staging area.
                // The final two bytes (CRC16) stay in the skid.
                // --------------------------------------------------
                if (pkt_byte_valid && out_pending && !out_stall && !out_full) begin
                    case (skid_cnt)
                        2'd0: begin skid0 <= pkt_byte; skid_cnt <= 2'd1; end
                        2'd1: begin skid1 <= pkt_byte; skid_cnt <= 2'd2; end
                        default: begin
                            out_mem[out_stage[OUT_AW-1:0]] <= skid0;
                            out_stage <= out_stage + 1'b1;
                            skid0 <= skid1;
                            skid1 <= pkt_byte;
                        end
                    endcase
                end

                // --------------------------------------------------
                // Halt control from endpoint 0
                // --------------------------------------------------
                if (ep_halt_set) begin
                    case (ep_halt_addr)
                        4'd1: halt1 <= 1'b1;
                        4'd2: halt2 <= 1'b1;
                        4'd3: halt3 <= 1'b1;
                        default: ;
                    endcase
                end
                if (ep_halt_clr) begin
                    case (ep_halt_addr)
                        4'd1: begin halt1 <= 1'b0; out_toggle <= 1'b0;
                                   out_pending <= 1'b0; end
                        4'd2: begin halt2 <= 1'b0; in_toggle <= 1'b0;
                                   in_ack_wait <= 1'b0; end
                        4'd3: begin halt3 <= 1'b0; end
                        default: ;
                    endcase
                end

                // --------------------------------------------------
                // Packet handling
                // --------------------------------------------------
                if (configured && rx_end && rx_pid_ok) begin
                    if (is_token) begin
                        if (pid_n == PID_OUT) begin
                            out_pending <= 1'b1;
                            out_stall   <= halt1 || (tok_ep != 4'd1);
                            // room for a whole packet, or it is refused
                            out_full    <= (out_count > OUT_DEPTH - EP_MAX_PACKET);
                            out_stage   <= out_wr;
                            skid_cnt    <= 2'd0;
                        end else if (pid_n == PID_IN) begin
                            if (tok_ep == 4'd2) begin
                                if (halt2) begin
                                    tx_start    <= 1'b1;
                                    tx_kind   <= KIND_HANDSHAKE;
                                    tx_pid    <= PID_STALL;
                                    tx_len    <= 7'd0;
                                    stall_count <= stall_count + 1'b1;
                                end else if (!tx_busy) begin
                                    if (in_ack_wait) begin
                                        // Retransmit the unacknowledged packet.
                                        tx_start    <= 1'b1;
                                        tx_kind   <= KIND_DATA;
                                        tx_pid    <= in_toggle ? PID_DATA1 : PID_DATA0;
                                        tx_len    <= in_tx_len;
                                        tx_offset <= in_rd[IN_AW-1:0];
                                    end else if (in_count != 0) begin
                                        tx_start    <= 1'b1;
                                        tx_kind   <= KIND_DATA;
                                        tx_pid    <= in_toggle ? PID_DATA1 : PID_DATA0;
                                        tx_len    <= (in_count > EP_MAX_PACKET) ?
                                                     EP_MAX_PACKET : in_count[6:0];
                                        tx_offset <= in_rd[IN_AW-1:0];
                                        in_tx_len <= (in_count > EP_MAX_PACKET) ?
                                                     EP_MAX_PACKET : in_count[6:0];
                                        in_ack_wait    <= 1'b1;
                                        zlp_pending    <= 1'b0;
                                    end else if (zlp_pending) begin
                                        tx_start    <= 1'b1;
                                        tx_kind   <= KIND_DATA;
                                        tx_pid    <= in_toggle ? PID_DATA1 : PID_DATA0;
                                        tx_len    <= 7'd0;
                                        in_tx_len <= 7'd0;
                                        in_ack_wait    <= 1'b1;
                                    end else begin
                                        tx_start    <= 1'b1;
                                        tx_kind   <= KIND_HANDSHAKE;
                                        tx_pid    <= PID_NAK;
                                        tx_len    <= 7'd0;
                                        nak_count <= nak_count + 1'b1;
                                    end
                                end
                            end else if (tok_ep == 4'd3) begin
                                if (halt3) begin
                                    tx_start    <= 1'b1;
                                    tx_kind   <= KIND_HANDSHAKE;
                                    tx_pid    <= PID_STALL;
                                    tx_len    <= 7'd0;
                                    stall_count <= stall_count + 1'b1;
                                end else begin
                                    tx_start    <= 1'b1;
                                    tx_kind   <= KIND_HANDSHAKE;
                                    tx_pid    <= PID_NAK;
                                    tx_len    <= 7'd0;
                                    nak_count <= nak_count + 1'b1;
                                end
                            end else begin
                                tx_start    <= 1'b1;
                                tx_kind   <= KIND_HANDSHAKE;
                                tx_pid    <= PID_STALL;
                                tx_len    <= 7'd0;
                                stall_count <= stall_count + 1'b1;
                            end
                        end
                    end else if (is_data && out_pending) begin
                        out_pending <= 1'b0;
                        skid_cnt    <= 2'd0;
                        if (out_stall) begin
                            tx_start    <= 1'b1;
                            tx_kind   <= KIND_HANDSHAKE;
                            tx_pid    <= PID_STALL;
                            tx_len    <= 7'd0;
                            stall_count <= stall_count + 1'b1;
                        end else if (out_full) begin
                            out_pending <= 1'b1;
                            tx_start    <= 1'b1;
                            tx_kind   <= KIND_HANDSHAKE;
                            tx_pid    <= PID_NAK;
                            tx_len    <= 7'd0;
                            nak_count <= nak_count + 1'b1;
                        end else if (!rx_crc_ok) begin
                            tx_start    <= 1'b1;
                            tx_kind   <= KIND_HANDSHAKE;
                            tx_pid    <= PID_NAK;
                            tx_len    <= 7'd0;
                            nak_count <= nak_count + 1'b1;
                        end else if (pid_n == (out_toggle ? PID_DATA1 : PID_DATA0)) begin
                            out_wr      <= out_stage;
                            out_toggle  <= ~out_toggle;
                            out_packets <= out_packets + 1'b1;
                            tx_start  <= 1'b1;
                            tx_kind <= KIND_HANDSHAKE;
                            tx_pid  <= PID_ACK;
                            tx_len  <= 7'd0;
                        end else begin
                            // Duplicate packet: acknowledge but discard.
                            tx_start  <= 1'b1;
                            tx_kind <= KIND_HANDSHAKE;
                            tx_pid  <= PID_ACK;
                            tx_len  <= 7'd0;
                        end
                    end else if (pid_n == PID_ACK) begin
                        if (in_ack_wait) begin
                            in_rd      <= in_rd + in_tx_len;
                            in_toggle  <= ~in_toggle;
                            in_ack_wait <= 1'b0;
                            in_packets <= in_packets + 1'b1;
                            if (in_tx_len == 7'd64 &&
                                in_count == {3'b000, in_tx_len})
                                zlp_pending <= 1'b1;
                            else if (in_tx_len == 7'd0)
                                zlp_pending <= 1'b0;
                        end
                    end
                end
            end
        end
    end
endmodule
