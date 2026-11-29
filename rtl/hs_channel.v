// hs_channel.v
//
// One direction of the high-speed relay: packets received by one PHY are transmitted
// by the other, cut-through.
//
// At high speed the PHYs work in ULPI synchronous mode and hand over bytes, so the
// relay works on bytes too.  Nothing is interpreted beyond the PID that the transmit
// command needs: the PID, every data byte and the CRC go out exactly as they came in,
// and a packet is on its way out again long before it has finished arriving.
//
//   source port                         destination port
//   rx_sop (PID) ----------------------> transmit command, CUSHION + 1 cycles later
//   rx_valid bytes --> 32-byte FIFO ---> data bytes, as fast as the PHY takes them
//   (FIFO runs dry) -------------------> STP: end of packet
//
// Why the short wait before transmitting: the transmitting PHY cannot be paused, so a
// few bytes must already be waiting to cover clock tolerance between the two links
// (+/-500 ppm each, about one byte over the longest packet) and the two PHYs inserting
// bit-stuffing pauses at different moments.  The wait is the same for every packet, so
// the gaps between packets are preserved.
//
// The end of a packet is "the FIFO is empty when the PHY wants the next byte".  That is
// reliable because of the cushion, and it does not depend on how quickly the receiving
// PHY reports the end of the packet.
//
// 60 MHz ULPI clock domain.

`default_nettype none

module hs_channel #(
    parameter integer CUSHION = 2       // cycles from the PID arriving to the transmit request (>= 1)
) (
    input  wire       clk,
    input  wire       rst,
    input  wire       en,

    // from the receiving port
    input  wire       s_sop,
    input  wire       s_valid,
    input  wire [7:0] s_data,
    input  wire       s_eop,
    input  wire       s_err,            // level: the PHY has flagged the current packet as bad

    // to the transmitting port
    output reg        t_start,
    output reg  [3:0] t_pid,
    output wire [7:0] t_data,
    output wire       t_avail,
    output reg        t_abort,
    input  wire       t_pop,
    input  wire       t_done,
    input  wire       t_fail,

    // statistics (saturating), for status and simulation
    output reg  [7:0] n_dropped         // packets not forwarded (overlap, bad PID, PHY busy)
);
    localparam [1:0] C_IDLE   = 2'd0,
                     C_DELAY  = 2'd1,
                     C_STREAM = 2'd2;

    reg [1:0] st;
    reg [3:0] dly;
    reg       taking;                   // bytes of the current source packet go into the FIFO

    reg [7:0] mem [0:31];
    reg [4:0] wp, rp;

    assign t_data  = mem[rp];
    assign t_avail = (wp != rp);

    wire pid_ok = (s_data[3:0] == ~s_data[7:4]);
    wire [4:0] wp_next = wp + 5'd1;

    always @(posedge clk) begin
        t_start <= 1'b0;

        if (s_valid && taking) begin
            mem[wp] <= s_data;
            wp      <= wp_next;
        end
        if (t_pop)
            rp <= rp + 5'd1;

        if (rst || !en) begin
            st        <= C_IDLE;
            taking    <= 1'b0;
            wp        <= 5'd0;
            rp        <= 5'd0;
            t_abort   <= 1'b0;
            dly       <= 4'd0;
            t_pid     <= 4'd0;
            if (rst) n_dropped <= 8'd0;
        end else begin
            // receive side
            if (s_sop) begin
                if (st == C_IDLE && pid_ok) begin
                    t_pid   <= s_data[3:0];
                    wp      <= 5'd0;
                    rp      <= 5'd0;
                    t_abort <= 1'b0;
                    taking  <= 1'b1;
                    if (CUSHION <= 1) begin
                        t_start <= 1'b1;
                        st      <= C_STREAM;
                    end else begin
                        dly <= CUSHION - 2;
                        st  <= C_DELAY;
                    end
                end else begin
                    // still sending the previous packet, or not a valid PID: do not forward
                    taking <= 1'b0;
                    if (n_dropped != 8'hFF) n_dropped <= n_dropped + 8'd1;
                end
            end
            if (s_valid && taking && wp_next == rp)
                t_abort <= 1'b1;                    // FIFO overrun: poison the packet
            if (taking && s_err)
                t_abort <= 1'b1;                    // receive error: pass it on as an error

            // transmit side
            case (st)
                C_DELAY: begin
                    if (dly == 4'd0) begin
                        t_start <= 1'b1;
                        st      <= C_STREAM;
                    end else begin
                        dly <= dly - 4'd1;
                    end
                end
                C_STREAM: begin
                    if (t_done) begin
                        st     <= C_IDLE;
                        taking <= 1'b0;
                        if (t_fail && n_dropped != 8'hFF) n_dropped <= n_dropped + 8'd1;
                    end
                end
                default: ;
            endcase
        end
    end
endmodule

`default_nettype wire
