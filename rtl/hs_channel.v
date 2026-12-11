// hs_channel.v
//
// One direction of the high-speed relay: packets received by one PHY are transmitted
// by the other, cut-through, with nothing held back.
//
// At high speed the PHYs work in ULPI synchronous mode and hand over bytes, so the
// relay works on bytes too.  Nothing is interpreted beyond the PID that the transmit
// command needs: the PID, every data byte and the CRC go out exactly as they came in.
//
//   source port                         destination port
//   PID sampled ----------------------> transmit command loaded on that same clock edge
//   byte sampled ---------------------> on the bus on that same edge if the PHY is
//                                       waiting for it, otherwise queued
//   two clocks without a byte --------> STP: end of packet
//
// The s_* inputs describe the source PHY's pins in the current cycle, not a registered
// copy, so there is no pipeline between the two PHYs other than the output register of
// the transmitting link.
//
// The queue: a transmitting PHY takes the PID and one byte, then nothing for about five
// clocks while it sends SYNC.  The source PHY keeps delivering during that time, so the
// bytes have to wait somewhere.  That is all the queue is for; no byte is put into it
// that could have gone out directly.
//
// End of packet.  The transmitting PHY cannot be paused: when it takes a byte, the next
// one, or the end, has to be decided on that clock edge.  The source PHY reports the end
// of a packet several clocks late, so that report alone cannot be waited for.  But at
// high speed a byte takes 8 to 10 bit times on the wire (bit stuffing), so bytes arrive
// one per clock with at most one empty clock in between.  Two empty clocks in a row
// therefore mean the packet is over.  When the transmitting PHY asks for a byte:
//
//   a byte is queued or arriving now           -> send it
//   none, and the source PHY reported the end,
//         or the last two clocks were empty    -> STP: end of packet
//   none, but a byte arrived one clock ago     -> the relay ran dry in the middle of a
//                                                 packet: end it as a transmit error (the
//                                                 PHY corrupts it on purpose) and count it
//
// A packet ended on the two-empty-clocks rule that turns out to have had more bytes is
// counted too (n_dropped).  Neither case can happen while both PHYs keep to the wire's
// rate; they are there so that a PHY which does not is noticed instead of producing
// packets that are quietly too short.
//
// 60 MHz ULPI clock domain.

`default_nettype none

module hs_channel #(
    parameter integer WAIT = 0          // extra clocks before the transmit command.  0 = none.
                                        // Only for experiments with a PHY that needs it.
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       en,

    // from the receiving port: its pins in the current cycle
    input  wire       s_sop,            // the byte on the pins is the PID of a new packet
    input  wire       s_valid,          // the byte on the pins is the next byte
    input  wire [7:0] s_data,
    input  wire       s_eop,            // the PHY reports the end of the packet
    input  wire       s_err,            // the PHY flags the packet as bad

    // to the transmitting port
    output wire       t_start,
    output wire [3:0] t_pid,
    output wire [7:0] t_data,
    output wire       t_avail,
    output wire       t_abort,
    input  wire       t_req,            // the PHY takes a byte now: next byte, end or abort is due
    input  wire       t_pop,            // t_data was taken
    input  wire       t_done,
    input  wire       t_fail,

    // statistics (saturating), for status and simulation
    output reg  [7:0] n_dropped         // packets not passed on whole (overlap, bad PID, PHY
                                        // busy, ran dry, cut short, queue overrun)
);
    localparam [1:0] C_IDLE   = 2'd0,
                     C_WAIT   = 2'd1,
                     C_STREAM = 2'd2;

    reg [1:0] st;
    reg [3:0] dly;
    reg [3:0] pid_r;
    reg       taking;                   // bytes on the source port belong to the packet being sent
    reg       src_end;                  // the source PHY has reported the end of that packet
    reg       quiet;                    // the previous clock brought no byte
    reg       abort_r;                  // packet poisoned: receive error or queue overrun
    reg       ovr;                      // ... by a queue overrun, to be counted when it is ended
    reg       watch;                    // ended on the two-empty-clocks rule; a later byte means it was cut

    reg [7:0] mem [0:31];
    reg [4:0] wp, rp;

    // PID 0 (0xF0, the extended token of Link Power Management) is not passed on:
    // the transmit command with PID 0 means "no PID" to the PHY, and the relay has
    // no handling of the sleep state the token asks for.  It is not counted as a
    // dropped packet either: leaving it out is on purpose.
    wire       pid_ok  = (s_data[3:0] == ~s_data[7:4]) && (s_data[3:0] != 4'h0);
    wire       accept  = en && s_sop && (st == C_IDLE) && pid_ok;
    wire       byte_in = s_valid && taking;
    wire       empty   = (wp == rp);
    wire [4:0] wp_next = wp + 5'd1;

    wire over = src_end || (s_eop && taking) || (quiet && !byte_in);
    wire dry  = empty && !byte_in && !over;

    assign t_start = (WAIT == 0) ? accept : (st == C_WAIT && dly == 4'd0);
    assign t_pid   = (WAIT == 0 || st == C_IDLE) ? s_data[3:0] : pid_r;
    assign t_data  = empty ? s_data : mem[rp];
    assign t_avail = !empty || byte_in;
    assign t_abort = abort_r || (s_err && taking) || dry;

    wire refused  = en && s_sop && !accept && s_data != 8'hF0;  // previous packet still going out, or bad PID
    wire overrun  = (st == C_STREAM) && t_req && ovr;
    wire ran_dry  = (st == C_STREAM) && t_req && dry;
    wire cut      = watch && s_valid;
    wire not_sent = (st == C_STREAM) && t_done && t_fail;

    always @(posedge clk) begin
        if (byte_in) begin
            mem[wp] <= s_data;
            wp      <= wp_next;
        end
        if (t_pop)
            rp <= rp + 5'd1;
        quiet <= !(byte_in || accept);

        if (rst || !en) begin
            st        <= C_IDLE;
            taking    <= 1'b0;
            src_end   <= 1'b0;
            abort_r   <= 1'b0;
            ovr       <= 1'b0;
            watch     <= 1'b0;
            wp        <= 5'd0;
            rp        <= 5'd0;
            dly       <= 4'd0;
            pid_r     <= 4'd0;
            if (rst) n_dropped <= 8'd0;
        end else begin
            if ((refused || ran_dry || cut || not_sent || overrun) && n_dropped != 8'hFF)
                n_dropped <= n_dropped + 8'd1;

            // ---- receive side ----
            if (s_sop) begin
                watch <= 1'b0;
                if (accept) begin
                    pid_r   <= s_data[3:0];
                    wp      <= 5'd0;
                    rp      <= 5'd0;
                    abort_r <= 1'b0;
                    ovr     <= 1'b0;
                    src_end <= 1'b0;
                    taking  <= 1'b1;
                    if (WAIT == 0) begin
                        st  <= C_STREAM;
                    end else begin
                        dly <= WAIT - 1;
                        st  <= C_WAIT;
                    end
                end else begin
                    taking <= 1'b0;
                end
            end
            if (byte_in && wp_next == rp) begin
                abort_r <= 1'b1;                    // queue overrun: poison the packet
                ovr     <= 1'b1;
            end
            if (overrun)
                ovr <= 1'b0;                        // counted once
            if (s_err && taking)
                abort_r <= 1'b1;                    // receive error: pass it on as an error
            if (s_eop) begin
                watch <= 1'b0;
                if (taking) src_end <= 1'b1;
            end
            if (cut)
                watch <= 1'b0;

            // ---- transmit side ----
            case (st)
                C_WAIT: begin
                    if (dly == 4'd0) st  <= C_STREAM;
                    else             dly <= dly - 4'd1;
                end
                C_STREAM: begin
                    // the transmitting PHY asked and got the end of the packet.  If that
                    // rests only on two empty clocks, keep an eye on the source.
                    if (t_req && !t_avail && !t_abort && !src_end && !s_eop)
                        watch <= 1'b1;
                    if (t_done) begin
                        st     <= C_IDLE;
                        taking <= 1'b0;
                    end
                end
                default: ;
            endcase
        end
    end
endmodule

`default_nettype wire
