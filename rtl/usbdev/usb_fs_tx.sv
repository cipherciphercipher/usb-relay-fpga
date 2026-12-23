`timescale 1ns/1ps

// USB 2.0 full-speed packet transmitter for the 6-pin serial PHY interface.
//
// TX DATA[2:0] = {TX_SE0, TX_DATA, TX_ENABLE}; TX_DATA is the differential
// value (DP for J).  Bits are generated at one bit per CLKS_PER_BIT clocks
// (five at 60 MHz).
//
// A raw bit source (SYNC, PID, token fields / data bytes, CRC) feeds a small
// FIFO.  The serialiser applies bit stuffing to everything after SYNC, NRZI
// encodes, and finishes with a two-bit SE0 EOP plus one J bit.
//
// Data bytes are read through data_addr/data_byte, so the caller keeps the
// packet payload in its own storage.
module usb_fs_tx #(
    parameter integer CLKS_PER_BIT = 5,
    // Idle clocks inserted after start before the first bit.  Gives the
    // host time to turn its receiver around after the previous packet.
    parameter integer START_DELAY_CLKS = 0
) (
    input  wire        clk,
    input  wire        reset_n,
    input  wire        start,
    input  wire [1:0]  kind,          // 0 token, 1 data, 2 handshake
    input  wire [3:0]  pid,
    input  wire [10:0] token_fields,
    input  wire [6:0]  data_len,
    output wire [6:0]  data_addr,
    input  wire [7:0]  data_byte,
    output reg         busy,
    output reg         done,
    output reg  [2:0]  serial_tx     // {TX_SE0, TX_DATA, TX_ENABLE}
);
    localparam [1:0] KIND_TOKEN = 0, KIND_DATA = 1, KIND_HANDSHAKE = 2;
    localparam [1:0] L_J = 2'b01, L_K = 2'b10;

    localparam [2:0] S_IDLE = 0, S_SYNC = 1, S_PID = 2, S_BODY = 3,
                     S_CRC5 = 4, S_CRC16 = 5, S_DONE = 6;

    // ------------------------------------------------------------------
    // Bit source
    // ------------------------------------------------------------------
    reg [2:0]  src_state;
    reg [15:0] sh;
    reg [5:0]  sh_left;
    reg [1:0]  kind_q;
    reg [3:0]  pid_q;
    reg [10:0] fields_q;
    reg [6:0]  data_len_q;
    reg [6:0]  byte_idx;
    reg [4:0]  crc5;
    reg [15:0] crc16;
    reg [4:0]  stuff_ones;
    reg        stuff_pending;

    assign data_addr = byte_idx;

    // ------------------------------------------------------------------
    // Bit FIFO
    // ------------------------------------------------------------------
    reg [7:0] fifo [0:15];
    reg [4:0] wr_ptr, rd_ptr;
    wire [4:0] fifo_count = wr_ptr - rd_ptr;
    wire       fifo_space = (fifo_count != 5'd16);
    wire       fifo_empty = (fifo_count == 5'd0);

    // ------------------------------------------------------------------
    // Serialiser
    // ------------------------------------------------------------------
    reg [2:0] bit_timer;
    reg [1:0] out_line;
    reg [1:0] eop_phase;
    reg [15:0] start_delay;

    wire [15:0] sh_next = {1'b0, sh[15:1]};

    wire [4:0] crc5_next = {1'b0, crc5[4:1]} ^
                          ((crc5[0] ^ sh[0]) ? 5'h14 : 5'h00);
    wire [15:0] crc16_next = {1'b0, crc16[15:1]} ^
                            ((crc16[0] ^ sh[0]) ? 16'hA001 : 16'h0000);

    always @(posedge clk) begin
        if (!reset_n) begin
            busy          <= 1'b0;
            done          <= 1'b0;
            serial_tx     <= 3'b000;
            src_state     <= S_IDLE;
            sh            <= 0;
            sh_left       <= 0;
            kind_q        <= 0;
            pid_q         <= 0;
            fields_q      <= 0;
            data_len_q    <= 0;
            byte_idx      <= 0;
            crc5          <= 5'h1F;
            crc16         <= 16'hFFFF;
            stuff_ones    <= 0;
            stuff_pending <= 0;
            wr_ptr        <= 0;
            rd_ptr        <= 0;
            bit_timer     <= 0;
            out_line      <= L_J;
            eop_phase     <= 0;
            start_delay   <= 0;
        end else if (!busy) begin
            serial_tx <= 3'b000;
            if (start) begin
                busy          <= 1'b1;
                done          <= 1'b0;
                src_state     <= S_SYNC;
                sh_left       <= 0;
                kind_q        <= kind;
                pid_q         <= pid;
                fields_q      <= token_fields;
                data_len_q    <= data_len;
                byte_idx      <= 0;
                crc5          <= 5'h1F;
                crc16         <= 16'hFFFF;
                stuff_ones    <= 0;
                stuff_pending <= 0;
                wr_ptr        <= 0;
                rd_ptr        <= 0;
                bit_timer     <= 0;
                out_line      <= L_J;
                eop_phase     <= 0;
                start_delay   <= START_DELAY_CLKS;
            end
        end else begin
            // ----------------------------------------------------------
            // Source: push raw bits into the FIFO, inserting stuff bits.
            // ----------------------------------------------------------
            if (fifo_space) begin
                if (stuff_pending) begin
                    fifo[wr_ptr[3:0]] <= 1'b0;
                    wr_ptr        <= wr_ptr + 1'b1;
                    stuff_pending <= 1'b0;
                    stuff_ones    <= 0;
                end else if (sh_left != 0) begin
                    fifo[wr_ptr[3:0]] <= sh[0];
                    wr_ptr  <= wr_ptr + 1'b1;
                    sh      <= sh_next;
                    sh_left <= sh_left - 1'b1;

                    if (src_state != S_SYNC) begin
                        if (sh[0]) begin
                            stuff_ones <= stuff_ones + 1'b1;
                            if (stuff_ones == 5)
                                stuff_pending <= 1'b1;
                        end else begin
                            stuff_ones <= 0;
                        end
                    end

                    if (src_state == S_SYNC && sh_left == 1) begin
                        src_state <= S_PID;
                    end else if (src_state == S_PID && sh_left == 1) begin
                        src_state <= S_BODY;
                    end else if (src_state == S_BODY) begin
                        if (kind_q == KIND_TOKEN) begin
                            crc5 <= crc5_next;
                            if (sh_left == 1)
                                src_state <= S_CRC5;
                        end else if (kind_q == KIND_DATA) begin
                            crc16 <= crc16_next;
                            if (sh_left == 1)
                                byte_idx <= byte_idx + 1'b1;
                        end
                    end
                end else begin
                    case (src_state)
                        S_SYNC: begin
                            sh       <= 16'h0080;   // SYNC, LSB first
                            sh_left  <= 8;
                        end
                        S_PID: begin
                            sh         <= {8'h00, ~pid_q, pid_q};
                            sh_left    <= 8;
                            stuff_ones <= 0;
                        end
                        S_BODY: begin
                            if (kind_q == KIND_TOKEN) begin
                                sh      <= {5'b00000, fields_q};
                                sh_left <= 11;
                            end else if (kind_q == KIND_DATA) begin
                                if (byte_idx < data_len_q) begin
                                    sh      <= {8'h00, data_byte};
                                    sh_left <= 8;
                                end else begin
                                    src_state <= S_CRC16;
                                end
                            end else begin
                                src_state <= S_DONE;
                            end
                        end
                        S_CRC5: begin
                            sh       <= {11'b0, crc5 ^ 5'h1F};
                            sh_left  <= 5;
                            src_state <= S_DONE;
                        end
                        S_CRC16: begin
                            sh       <= crc16 ^ 16'hFFFF;
                            sh_left  <= 16;
                            src_state <= S_DONE;
                        end
                        default: ;
                    endcase
                end
            end

            // ----------------------------------------------------------
            // Serialiser: one bit per CLKS_PER_BIT clocks, NRZI encoded.
            // ----------------------------------------------------------
            if (start_delay != 0) begin
                start_delay <= start_delay - 1'b1;
            end else if (bit_timer == CLKS_PER_BIT - 1) begin
                bit_timer <= 0;
                if (!fifo_empty) begin
                    if (fifo[rd_ptr[3:0]][0] == 1'b0)
                        out_line <= ~out_line;
                    serial_tx <= {1'b0, (fifo[rd_ptr[3:0]][0] == 1'b0) ?
                                      ~out_line[0] : out_line[0], 1'b1};
                    rd_ptr <= rd_ptr + 1'b1;
                end else if (src_state == S_DONE) begin
                    case (eop_phase)
                        2'd0: begin
                            serial_tx <= 3'b101;   // SE0
                            eop_phase <= 2'd1;
                        end
                        2'd1: begin
                            serial_tx <= 3'b101;   // SE0
                            eop_phase <= 2'd2;
                        end
                        2'd2: begin
                            serial_tx <= 3'b011;   // J
                            eop_phase <= 2'd3;
                        end
                        default: begin
                            serial_tx <= 3'b000;
                            busy      <= 1'b0;
                            done      <= 1'b1;
                        end
                    endcase
                end
            end else begin
                bit_timer <= bit_timer + 1'b1;
            end
        end
    end
endmodule
