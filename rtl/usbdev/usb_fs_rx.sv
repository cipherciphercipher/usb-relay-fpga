`timescale 1ns/1ps

// USB 2.0 full-speed packet receiver for the 6-pin serial PHY interface.
//
// The PHY presents {RX_RCV, RX_DM, RX_DP} on DATA[6:4].  RX_DP/RX_DM are the
// single-ended line state ({DM, DP}); RX_RCV is the differential value.  At
// 60 MHz a full-speed bit is five clocks, so the receiver recovers bit timing
// by resetting a 5-clock phase counter on every line transition (NRZI always
// changes for a 0 bit) and sampling in the middle of the bit.
//
// Decoded bits are NRZI-decoded, bit-unstuffed and assembled into bytes.  The
// packet buffer holds everything after the PID (token: 2 bytes, data:
// payload + CRC16, handshake: none), but only the first eight bytes are kept
// for random access; every byte is also emitted as a stream
// (pkt_byte_valid/pkt_byte) so long data payloads need no wide register file.
// CRC5/CRC16 and the PID complement are checked when the EOP arrives.  A long
// SE0 is a bus reset, not an EOP.
module usb_fs_rx #(
    parameter integer CLKS_PER_BIT = 5,
    parameter integer RESET_CLKS   = 150,   // 2.5 us at 60 MHz
    parameter integer MAX_BYTES    = 66
) (
    input  wire                    clk,
    input  wire                    reset_n,
    input  wire [1:0]              line,       // {DM, DP}, asynchronous
    output reg  [7:0]              pkt_pid,
    output reg  [6:0]              pkt_len,
    output wire [MAX_BYTES*8-1:0]  pkt_data,
    output reg                     pkt_end,    // one-cycle pulse at EOP
    output reg                     pkt_pid_ok,
    output reg                     pkt_crc_ok,
    output reg                     pkt_stuff_err,
    output reg                     pkt_byte_valid,
    output reg  [7:0]              pkt_byte,
    output reg                     bus_reset,  // one-cycle pulse
    output reg                     reset_active,
    output reg  [1:0]              line_state
);
    localparam [1:0] L_SE0 = 2'b00, L_J = 2'b01, L_K = 2'b10;

    localparam [2:0] S_IDLE = 0, S_SYNC = 1, S_PID = 2, S_BODY = 3, S_EOP = 4;

    // ------------------------------------------------------------------
    // Input synchroniser and two-sample line filter.  A one-clock glitch
    // (PHY skew between the single-ended pins) cannot move the line.
    // ------------------------------------------------------------------
    reg [1:0] line_s0, line_s1, line_a, line_f;

    always @(posedge clk) begin
        if (!reset_n) begin
            line_s0 <= L_J;
            line_s1 <= L_J;
            line_a  <= L_J;
            line_f  <= L_J;
        end else begin
            line_s0 <= line;
            line_s1 <= line_s0;
            line_a  <= line_s1;
            if (line_s1 == line_a)
                line_f <= line_s1;
        end
    end

    // ------------------------------------------------------------------
    // Bus reset detector: SE0 held for RESET_CLKS clocks.
    // ------------------------------------------------------------------
    reg [8:0] se0_cnt;

    always @(posedge clk) begin
        bus_reset <= 1'b0;
        if (!reset_n) begin
            se0_cnt      <= 0;
            reset_active <= 1'b0;
        end else if (line_f == L_SE0) begin
            if (se0_cnt < RESET_CLKS) begin
                se0_cnt <= se0_cnt + 1'b1;
            end else if (!reset_active) begin
                reset_active <= 1'b1;
                bus_reset    <= 1'b1;
            end
        end else begin
            se0_cnt      <= 0;
            reset_active <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // Bit recovery and packet state machine.
    // ------------------------------------------------------------------
    reg [2:0]  phase;
    reg [1:0]  line_prev;
    reg [1:0]  last_sample;
    reg [2:0]  state;

    // NRZI: a transition is a 0 bit, no transition is a 1 bit.
    wire bit_now = (line_f == last_sample);

    // Only the first eight bytes need random access: endpoint 0 reads the
    // SETUP fields and the short class/vendor payloads, and the endpoint
    // demultiplexer reads the token fields.  Longer data payloads are
    // consumed as a byte stream (pkt_byte_valid/pkt_byte) by the CDC engine,
    // so the packet buffer is just this eight-byte prefix instead of a
    // MAX_BYTES-wide register file with a huge indexed write decoder.
    reg [63:0] pkt_prefix;
    assign pkt_data = {{(MAX_BYTES-8){8'h00}}, pkt_prefix};

    reg [7:0]  sync_sr;
    reg [3:0]  sync_cnt;
    reg [7:0]  pid_sr;
    reg [3:0]  pid_cnt;
    reg [3:0]  ones;
    reg [7:0]  byte_sr;
    reg [3:0]  byte_cnt;
    reg [6:0]  byte_idx;
    reg [15:0] body_cnt;
    reg [15:0] crc16;
    reg [15:0] delay16;
    reg [4:0]  crc5;
    reg [4:0]  crc5_tx;
    reg [4:0]  rx_crc5;
    reg        stuff_err;

    wire sample_now = (phase == (CLKS_PER_BIT / 2));

    // CRC helpers over the bit currently being processed.
    wire       fb16 = crc16[0] ^ delay16[0];
    wire [15:0] crc16_next = {1'b0, crc16[15:1]} ^ (fb16 ? 16'hA001 : 16'h0000);

    wire       fb5 = crc5[0] ^ bit_now;
    wire [4:0] crc5_next = {1'b0, crc5[4:1]} ^ (fb5 ? 5'h14 : 5'h00);

    function automatic is_token(input [3:0] p);
        case (p)
            4'h1, 4'h9, 4'h5, 4'hd, 4'h4: is_token = 1'b1;
            default:                     is_token = 1'b0;
        endcase
    endfunction

    function automatic is_data(input [3:0] p);
        case (p)
            4'h3, 4'hb, 4'h7, 4'hf: is_data = 1'b1;
            default:                is_data = 1'b0;
        endcase
    endfunction

    always @(posedge clk) begin
        if (!reset_n) begin
            state         <= S_IDLE;
            phase         <= 0;
            line_prev     <= L_J;
            last_sample   <= L_J;
            sync_sr       <= 0;
            sync_cnt      <= 0;
            pid_sr        <= 0;            pid_cnt       <= 0;
            ones          <= 0;
            byte_sr       <= 0;
            byte_cnt      <= 0;
            byte_idx      <= 0;
            body_cnt      <= 0;
            crc16         <= 16'hFFFF;
            delay16       <= 0;
            crc5          <= 5'h1F;
            crc5_tx       <= 0;
            rx_crc5       <= 0;
            stuff_err     <= 0;
            pkt_pid       <= 0;
            pkt_len       <= 0;
            pkt_prefix    <= 0;
            pkt_end       <= 0;
            pkt_pid_ok    <= 0;
            pkt_crc_ok    <= 0;
            pkt_stuff_err <= 0;
            pkt_byte_valid <= 0;
            pkt_byte      <= 0;
            line_state    <= L_J;
        end else begin
            line_state <= line_f;
            pkt_end    <= 1'b0;
            pkt_byte_valid <= 1'b0;

            // Five-clock bit phase, resynchronised on every transition.
            line_prev <= line_f;
            if (line_f != line_prev)
                phase <= 0;
            else if (phase == CLKS_PER_BIT - 1)
                phase <= 0;
            else
                phase <= phase + 1'b1;

            if (reset_active) begin
                state     <= S_IDLE;
                sync_sr   <= 0;
                ones      <= 0;
                stuff_err <= 0;
            end else begin
                case (state)
                    // --------------------------------------------------
                    S_IDLE: begin
                        // Idle is J; the SYNC field starts with K.
                        if (line_f == L_K) begin
                            state       <= S_SYNC;
                            sync_sr     <= 8'h00;
                            sync_cnt    <= 0;
                            last_sample <= L_J;
                            phase       <= 0;
                        end
                    end
                    // --------------------------------------------------
                    S_SYNC: if (sample_now) begin
                        if (line_f == L_SE0) begin
                            state <= S_IDLE;
                        end else begin
                            last_sample <= line_f;
                            sync_sr     <= {bit_now, sync_sr[7:1]};
                            sync_cnt    <= sync_cnt + 1'b1;
                            if (sync_cnt >= 7 &&
                                {bit_now, sync_sr[7:1]} == 8'h80) begin
                                state     <= S_PID;
                                pid_sr    <= 0;
                                pid_cnt   <= 0;
                                ones      <= 0;
                                stuff_err <= 0;
                            end
                        end
                    end
                    // --------------------------------------------------
                    S_PID: if (sample_now) begin
                        if (line_f == L_SE0) begin
                            state <= S_IDLE;
                        end else begin
                            last_sample <= line_f;
                            if (ones == 6) begin
                                if (bit_now) stuff_err <= 1'b1;
                                ones <= 0;
                            end else begin
                                pid_sr <= {bit_now, pid_sr[7:1]};
                                ones   <= bit_now ? ones + 1'b1 : 4'd0;
                                if (pid_cnt == 7) begin
                                    pkt_pid   <= {bit_now, pid_sr[7:1]};
                                    state     <= S_BODY;
                                    byte_sr   <= 0;
                                    byte_cnt  <= 0;
                                    byte_idx  <= 0;
                                    body_cnt  <= 0;
                                    crc16     <= 16'hFFFF;
                                    delay16   <= 0;
                                    crc5      <= 5'h1F;
                                    crc5_tx   <= 0;
                                    rx_crc5   <= 0;
                                end else begin
                                    pid_cnt <= pid_cnt + 1'b1;
                                end
                            end
                        end
                    end
                    // --------------------------------------------------
                    S_BODY: if (sample_now) begin
                        if (line_f == L_SE0) begin
                            // EOP: validate what was received.
                            pkt_end    <= 1'b1;
                            pkt_len    <= byte_idx;
                            pkt_pid_ok <= (pkt_pid[7:4] == ~pkt_pid[3:0]);
                            pkt_stuff_err <= stuff_err;
                            if (is_token(pkt_pid[3:0]))
                                pkt_crc_ok <= (rx_crc5 == crc5_tx);
                            else if (is_data(pkt_pid[3:0]))
                                pkt_crc_ok <= (crc16 == (delay16 ^ 16'hFFFF));
                            else
                                pkt_crc_ok <= 1'b1;
                            state <= S_EOP;
                        end else begin
                            last_sample <= line_f;
                            if (ones == 6) begin
                                // Stuff bit: must be 0, and is discarded.
                                if (bit_now) stuff_err <= 1'b1;
                                ones <= 0;
                            end else begin
                                ones <= bit_now ? ones + 1'b1 : 4'd0;

                                // Byte assembly, LSB first.
                                byte_sr <= {bit_now, byte_sr[7:1]};
                                if (byte_cnt == 7) begin
                                    if (byte_idx < 8)
                                        pkt_prefix[byte_idx*8 +: 8] <=
                                            {bit_now, byte_sr[7:1]};
                                    pkt_byte       <= {bit_now, byte_sr[7:1]};
                                    pkt_byte_valid <= 1'b1;
                                    byte_idx <= byte_idx + 1'b1;
                                    byte_cnt <= 0;
                                end else begin
                                    byte_cnt <= byte_cnt + 1'b1;
                                end

                                // CRC16 with a 16-bit delay: the engine only
                                // starts once the delay line is full, so at
                                // EOP it has processed exactly the payload
                                // and delay16 holds the received CRC.
                                if (body_cnt >= 16) crc16 <= crc16_next;
                                delay16 <= {bit_now, delay16[15:1]};

                                // CRC5 over the first 11 bits, then collect
                                // the five transmitted CRC bits.
                                if (body_cnt < 11) begin
                                    crc5 <= crc5_next;
                                    if (body_cnt == 10)
                                        crc5_tx <= crc5_next ^ 5'h1F;
                                end else if (body_cnt < 16) begin
                                    rx_crc5 <= {bit_now, rx_crc5[4:1]};
                                end
                                body_cnt <= body_cnt + 1'b1;
                            end
                        end
                    end
                    // --------------------------------------------------
                    S_EOP: begin
                        // Wait for the EOP tail to return to J.
                        if (line_f == L_J)
                            state <= S_IDLE;
                    end
                    default: state <= S_IDLE;
                endcase
            end
        end
    end
endmodule
