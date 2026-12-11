// ulpi_port.v
//
// ULPI link for one PHY.  One instance per PHY, 60 MHz ULPI clock domain.
//
// Control operations (command port):
//   OP_WRITE   write one PHY register (immediate TXCMD register write)
//   OP_ENTER   write Interface Control to put the PHY in 6-pin FS/LS serial mode,
//              then hand the data pins over to the serial signals
//   OP_EXIT    leave serial mode (assert STP, wait for the PHY to give the bus back)
//
// Synchronous-mode data (used for high speed):
//   receive    every packet the PHY delivers is decoded straight from the pins as
//              rxn_sop (PID byte), rxn_valid (each further byte), rxn_eop and rxn_err.
//              These are valid in the cycle the pins carry the byte, so whatever uses
//              them acts on the same clock edge that samples it.  rx_sop is rxn_sop one
//              clock later, for logic that is in no hurry.
//   transmit   tx_start with a PID puts the transmit command on the bus at that clock
//              edge if the bus is free; the bytes after the PID are pulled from a
//              first-word-fall-through source (tx_data / tx_avail / tx_pop).  When the
//              PHY takes a byte (tx_req) and the source has none, the packet ends;
//              with tx_abort it ends as a transmit error.
//   chirp      chirp_en sends an unbroken K or J (PHY in chirp mode) until released
//   RXCMD      line state and host-disconnect are decoded and exported
//
// The link idles the bus at 0x00 and gets out of the way whenever the PHY asserts DIR.
// A register write or a transmit command interrupted by DIR is retried.
//
// 6-pin serial mode pin map (ULPI 1.1, section 3.10):
//   DATA[0] tx_enable  (link -> PHY)
//   DATA[1] tx_dat     (link -> PHY)   1 = D+ high / D- low
//   DATA[2] tx_se0     (link -> PHY)
//   DATA[3] int        (PHY -> link)   unused here
//   DATA[4] rx_dp      (PHY -> link)
//   DATA[5] rx_dm      (PHY -> link)
//   DATA[6] rx_rcv     (PHY -> link)   differential receiver
//   DATA[7] reserved   (PHY -> link)
// The serial pins are asynchronous: ser_tx_* come from the repeater's fast clock,
// ser_rx_* go to it.

`default_nettype none

module ulpi_port #(
    parameter CLOCK_SUSPEND_M = 1'b1    // Interface Control bit 3: keep the PHY clock running in serial mode
) (
    input  wire       clk,
    input  wire       rst,

    // ULPI pins (tri-state split into in / out / output-enable)
    input  wire [7:0] data_i,
    output wire [7:0] data_o,
    output wire [7:0] data_oe,
    input  wire       dir,
    input  wire       nxt,
    output reg        stp,

    // command port
    input  wire       cmd_start,        // one-cycle strobe; ignored while cmd_busy.  A command
                                        // given during a packet or chirp runs when that ends
    input  wire [1:0] cmd_op,
    input  wire [5:0] cmd_addr,
    input  wire [7:0] cmd_wdata,
    output reg        cmd_busy,
    output reg        cmd_done,         // one-cycle strobe

    // serial mode
    output reg        serial,           // data pins carry the serial signals
    input  wire       ser_tx_en,
    input  wire       ser_tx_dat,
    input  wire       ser_tx_se0,
    output wire       ser_rx_dp,
    output wire       ser_rx_dm,
    output wire       ser_rx_rcv,

    // RXCMD status (synchronous mode)
    output reg  [1:0] linestate,
    output reg        host_disc,        // strobe: PHY reported a high-speed disconnect

    // receive stream (synchronous mode), straight from the pins of the current cycle
    output wire       rxn_sop,          // rxn_data is the PID byte of a new packet
    output wire       rxn_valid,        // rxn_data is the next byte
    output wire [7:0] rxn_data,
    output wire       rxn_eop,          // packet over
    output wire       rxn_err,          // the PHY flags a receive error in this packet
    output reg        rx_sop,           // strobe: rxn_sop, one clock later

    // transmit stream (synchronous mode)
    input  wire       tx_start,         // strobe
    input  wire [3:0] tx_pid,
    input  wire [7:0] tx_data,          // next byte to send, valid when tx_avail
    input  wire       tx_avail,
    input  wire       tx_abort,         // end the packet with a transmit error
    output wire       tx_req,           // the PHY takes the byte on the bus this cycle
    output wire       tx_pop,           // tx_data taken this cycle
    output reg        tx_done,          // strobe: packet finished
    output reg        tx_fail,          // valid with tx_done: it could not be sent

    // chirp (PHY must be in chirp mode: OpMode 10)
    input  wire       chirp_en,
    input  wire       chirp_k           // 1 = K (0x00), 0 = J (0xFF)
);
    localparam [1:0] OP_WRITE = 2'd0,
                     OP_ENTER = 2'd1,
                     OP_EXIT  = 2'd2;

    localparam [5:0] REG_IFACE_CTRL = 6'h07;

    localparam [4:0] S_IDLE     = 5'd0,
                     S_WAIT     = 5'd1,     // wait until the bus is ours
                     S_CMD      = 5'd2,     // TXCMD (register write) on the bus
                     S_DATA     = 5'd3,     // register data on the bus
                     S_STOP     = 5'd4,     // STP
                     S_ARM      = 5'd5,     // serial entry: wait for the PHY to take the bus
                     S_EXIT_STP = 5'd6,     // serial exit: STP high until DIR drops
                     S_EXIT_REL = 5'd7,     // release STP
                     S_GAP      = 5'd8,     // one idle cycle, then report done
                     S_DONE     = 5'd9,
                     S_TX_WAIT  = 5'd10,    // packet: wait until the bus is ours
                     S_TX_CMD   = 5'd11,    // packet: TXCMD with the PID
                     S_TX_DATA  = 5'd12,    // packet: data bytes
                     S_TX_STP   = 5'd13,    // packet / chirp: STP
                     S_CH_WAIT  = 5'd14,    // chirp: wait until the bus is ours
                     S_CH_CMD   = 5'd15,    // chirp: TXCMD (no PID)
                     S_CH_DATA  = 5'd16;    // chirp: constant data

    reg [4:0]  st;
    reg [7:0]  out;
    reg [1:0]  op;
    reg [5:0]  addr;
    reg [7:0]  wdata;
    reg        dir_q;
    reg        arm;                 // serial entry pending: keep DATA[2:0] driven low
    reg [2:0]  dir_hi;
    reg [11:0] cnt;
    reg        tx_pend;
    reg        cmd_pend;
    reg [3:0]  pid;
    reg        tx_report;           // S_TX_STP ends a packet (not a chirp)

    wire bus_free = !dir && !dir_q; // ours for two samples: covers the turnaround cycle
    wire [7:0] chirp_byte = chirp_k ? 8'h00 : 8'hFF;

    assign tx_req = (st == S_TX_CMD || st == S_TX_DATA) && nxt && !dir;
    assign tx_pop = tx_req && tx_avail && !tx_abort;

    always @(posedge clk) begin
        dir_q    <= dir;
        cmd_done <= 1'b0;
        tx_done  <= 1'b0;

        if (rst) begin
            st        <= S_IDLE;
            out       <= 8'h00;
            stp       <= 1'b0;
            cmd_busy  <= 1'b0;
            serial    <= 1'b0;
            arm       <= 1'b0;
            dir_hi    <= 3'd0;
            cnt       <= 12'd0;
            op        <= OP_WRITE;
            addr      <= 6'd0;
            wdata     <= 8'd0;
            tx_pend   <= 1'b0;
            cmd_pend  <= 1'b0;
            tx_fail   <= 1'b0;
            tx_report <= 1'b0;
            pid       <= 4'd0;
        end else begin
            if (tx_start) begin
                tx_pend <= 1'b1;
                pid     <= tx_pid;
            end
            // A command is latched whenever it arrives and runs as soon as the link is
            // idle, so one given while a packet or a chirp is going out is not lost.
            if (cmd_start && !cmd_busy) begin
                cmd_pend <= 1'b1;
                cmd_busy <= 1'b1;
                op       <= cmd_op;
                if (cmd_op == OP_ENTER) begin
                    addr  <= REG_IFACE_CTRL;
                    wdata <= {4'b0000, CLOCK_SUSPEND_M, 3'b001};   // 6-pin FsLsSerialMode
                end else begin
                    addr  <= cmd_addr;
                    wdata <= cmd_wdata;
                end
            end

            case (st)
                S_IDLE: begin
                    out <= 8'h00;
                    stp <= 1'b0;
                    cnt <= 12'd0;
                    if (cmd_pend) begin
                        cmd_pend <= 1'b0;
                        st       <= (op == OP_EXIT) ? S_EXIT_STP : S_WAIT;
                    end else if (cmd_start && !cmd_busy) begin
                        cmd_pend <= 1'b0;           // idle already: start at once
                        st       <= (cmd_op == OP_EXIT) ? S_EXIT_STP : S_WAIT;
                    end else if (tx_start && !serial) begin
                        // straight onto the bus if it is free, to keep the relay delay short
                        tx_pend <= 1'b0;
                        tx_fail <= 1'b0;
                        if (bus_free) begin
                            out <= {4'b0100, tx_pid};
                            st  <= S_TX_CMD;
                        end else begin
                            st  <= S_TX_WAIT;
                        end
                    end else if (tx_pend && !serial) begin
                        tx_pend <= 1'b0;
                        tx_fail <= 1'b0;
                        st      <= S_TX_WAIT;
                    end else if (chirp_en && !serial) begin
                        st <= S_CH_WAIT;
                    end
                end

                // ---------------- register write ----------------
                S_WAIT: begin
                    out <= 8'h00;
                    if (bus_free) begin
                        out <= {2'b10, addr};
                        st  <= S_CMD;
                    end
                end

                S_CMD: begin
                    if (dir) begin                  // PHY took the bus: write aborted, retry
                        out <= 8'h00;
                        st  <= S_WAIT;
                    end else if (nxt) begin
                        out <= wdata;
                        st  <= S_DATA;
                    end
                end

                S_DATA: begin
                    if (dir) begin
                        out <= 8'h00;
                        st  <= S_WAIT;
                    end else if (nxt) begin
                        out <= 8'h00;
                        stp <= 1'b1;
                        st  <= S_STOP;
                    end
                end

                S_STOP: begin
                    stp    <= 1'b0;
                    cnt    <= 12'd0;
                    dir_hi <= 3'd0;
                    if (op == OP_ENTER) begin
                        arm <= 1'b1;
                        st  <= S_ARM;
                    end else begin
                        st  <= S_GAP;
                    end
                end

                // ---------------- serial mode entry / exit ----------------
                // The PHY asserts DIR when it switches the bus to the serial format.
                // Four DIR-high samples in a row tell that apart from a stray RXCMD.
                // If DIR never comes (a PHY that keeps DIR low in serial mode) give up
                // waiting after 64 cycles and switch anyway.
                S_ARM: begin
                    cnt    <= cnt + 12'd1;
                    dir_hi <= dir ? dir_hi + 3'd1 : 3'd0;
                    if (dir_hi == 3'd3 || cnt == 12'd63) begin
                        serial <= 1'b1;
                        arm    <= 1'b0;
                        st     <= S_GAP;
                    end
                end

                // STP is the request; the PHY answers by dropping DIR.
                S_EXIT_STP: begin
                    stp <= 1'b1;
                    cnt <= cnt + 12'd1;
                    if ((cnt >= 12'd4 && !dir) || cnt == 12'd4095) begin
                        serial <= 1'b0;
                        st     <= S_EXIT_REL;
                    end
                end

                S_EXIT_REL: begin
                    stp <= 1'b0;
                    st  <= S_GAP;
                end

                S_GAP: begin
                    st <= S_DONE;
                end

                S_DONE: begin
                    cmd_busy <= 1'b0;
                    cmd_done <= 1'b1;
                    st       <= S_IDLE;
                end

                // ---------------- packet transmit ----------------
                // If the PHY is busy for too long the packet is dropped rather than
                // sent late into somebody else's turn.
                S_TX_WAIT: begin
                    out <= 8'h00;
                    cnt <= cnt + 12'd1;
                    if (bus_free) begin
                        out <= {4'b0100, pid};
                        st  <= S_TX_CMD;
                    end else if (cnt == 12'd31) begin
                        tx_fail <= 1'b1;
                        tx_done <= 1'b1;
                        st      <= S_IDLE;
                    end
                end

                S_TX_CMD, S_TX_DATA: begin
                    if (dir) begin
                        out <= 8'h00;
                        if (st == S_TX_CMD) begin
                            st <= S_TX_WAIT;        // not accepted yet: try again
                        end else begin
                            tx_fail <= 1'b1;
                            tx_done <= 1'b1;
                            st      <= S_IDLE;
                        end
                    end else if (nxt) begin
                        tx_report <= 1'b1;
                        if (tx_abort) begin         // non-zero data with STP = transmit error
                            out <= 8'hFF;
                            stp <= 1'b1;
                            st  <= S_TX_STP;
                        end else if (tx_avail) begin
                            out <= tx_data;
                            st  <= S_TX_DATA;
                        end else begin              // source ran dry: that was the last byte
                            out <= 8'h00;
                            stp <= 1'b1;
                            st  <= S_TX_STP;
                        end
                    end
                end

                S_TX_STP: begin
                    stp       <= 1'b0;
                    out       <= 8'h00;
                    tx_done   <= tx_report;
                    tx_report <= 1'b0;
                    st        <= S_IDLE;
                end

                // ---------------- chirp ----------------
                S_CH_WAIT: begin
                    out <= 8'h00;
                    if (!chirp_en) begin
                        st <= S_IDLE;
                    end else if (bus_free) begin
                        out <= 8'h40;               // transmit, no PID
                        st  <= S_CH_CMD;
                    end
                end

                S_CH_CMD: begin
                    if (dir) begin
                        out <= 8'h00;
                        st  <= S_CH_WAIT;
                    end else if (nxt) begin
                        out <= chirp_byte;
                        st  <= S_CH_DATA;
                    end
                end

                S_CH_DATA: begin
                    out <= chirp_byte;
                    if (dir) begin
                        out <= 8'h00;
                        st  <= S_CH_WAIT;
                    end else if (!chirp_en) begin
                        out       <= 8'h00;
                        stp       <= 1'b1;
                        tx_report <= 1'b0;
                        st        <= S_TX_STP;
                    end
                end

                default: st <= S_IDLE;
            endcase
        end
    end

    // ---------------- receive decode ----------------
    // While DIR is high: NXT high = data byte, NXT low = RXCMD.  The first cycle of DIR
    // is the turnaround and carries nothing.
    //
    // RXCMD bits [5:4]: 00 idle, 01 RxActive, 11 RxActive + RxError, 10 HostDisconnect.
    // A packet ends when RxActive goes away or when the PHY gives the bus back.
    reg in_pkt;

    wire rx_live = !(rst || serial || arm);
    wire rx_byte = rx_live && dir && dir_q && nxt;
    wire rx_cmd  = rx_live && dir && dir_q && !nxt;

    assign rxn_sop   = rx_byte && !in_pkt;
    assign rxn_valid = rx_byte && in_pkt;
    assign rxn_data  = data_i;
    assign rxn_err   = rx_cmd && in_pkt && (data_i[5:4] == 2'b11);
    assign rxn_eop   = rx_live && in_pkt && ((rx_cmd && !data_i[4]) || (!dir && dir_q));

    always @(posedge clk) begin
        rx_sop    <= rxn_sop;
        host_disc <= rx_cmd && (data_i[5:4] == 2'b10);

        if (!rx_live) begin
            in_pkt    <= 1'b0;
            linestate <= 2'b00;
        end else begin
            if (rx_cmd)  linestate <= data_i[1:0];
            if (rxn_sop) in_pkt <= 1'b1;
            if (rxn_eop) in_pkt <= 1'b0;
        end
    end

    // ---------------- pin multiplexing ----------------
    //   synchronous mode : drive `out` whenever the PHY is not driving (DIR low)
    //   arming           : as above, but DATA[2:0] stay driven low so tx_enable never floats
    //   serial mode      : DATA[2:0] are ours, DATA[7:3] belong to the PHY
    wire [7:0] ser_o = {5'b00000, ser_tx_se0, ser_tx_dat, ser_tx_en};

    assign data_o  = serial ? ser_o : out;
    assign data_oe = serial ? 8'b0000_0111
                            : {{5{~dir}}, {3{~dir | arm}}};

    assign ser_rx_dp  = serial & data_i[4];
    assign ser_rx_dm  = serial & data_i[5];
    assign ser_rx_rcv = serial & data_i[6];
endmodule

`default_nettype wire
