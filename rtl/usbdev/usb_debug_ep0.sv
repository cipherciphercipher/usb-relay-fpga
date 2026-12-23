`timescale 1ns/1ps

// USB 2.0 full-speed control endpoint 0 for the FPGA debug device.
//
// Handles the standard enumeration requests (GET_DESCRIPTOR, SET_ADDRESS,
// SET_CONFIGURATION, GET_STATUS, CLEAR/SET_FEATURE, GET_CONFIGURATION,
// SET_INTERFACE), the CDC-ACM class requests (SET_LINE_CODING,
// GET_LINE_CODING, SET_CONTROL_LINE_STATE) and three vendor requests:
//   bRequest 0x01, IN : returns the 32-bit scratch register (little endian)
//   bRequest 0x02, OUT: writes the 32-bit scratch register (little endian)
//   bRequest 0x03, IN : returns the four 32-bit debug inputs
//   bRequest 0x04, IN : returns four more 32-bit debug inputs (link/session)
//
// The configuration descriptor depends on VENDOR_IF:
//   0: a CDC-ACM function: a communication interface (class 02/02/01) with
//      header, call-management, ACM and union functional descriptors plus an
//      interrupt IN notification endpoint, and a data interface (class 0A)
//      with one bulk OUT and one bulk IN endpoint.
//   1: one vendor-specific interface (class FF/00/00) with bulk OUT EP1 and
//      bulk IN EP2.  No class requests are defined, so they STALL.
//
// The packet transmitter is instantiated here because the packet payload
// lives in resp_data and is read through the TX data_addr/data_byte port.
module usb_debug_ep0 #(
    parameter [15:0]  ID_VENDOR  = 16'h1209,
    parameter [15:0]  ID_PRODUCT = 16'h0001,
    // What a read of vendor request 0x5F answers (see the vendor requests below).
    parameter [7:0]   CH343_VERSION = 8'h40,
    parameter [7:0]   CH343_TYPE    = 8'h10,
    // 0: CDC-ACM function.  1: one vendor-specific interface (bulk EP1 OUT /
    // EP2 IN) that libusb can claim without a kernel driver.
    parameter         VENDOR_IF = 0,
    parameter integer MAX_BYTES = 66,
    parameter integer CLKS_PER_BIT = 5
) (
    input  wire                    clk,
    input  wire                    reset_n,
    input  wire                    bus_reset,
    // RX packet interface (already demultiplexed to endpoint 0)
    input  wire [7:0]              rx_pid,
    input  wire [6:0]              rx_len,
    input  wire [MAX_BYTES*8-1:0]  rx_data,
    input  wire                    rx_end,
    input  wire                    rx_pid_ok,
    input  wire                    rx_crc_ok,
    // PHY serial transmit
    output wire [2:0]              serial_tx,
    output wire                    tx_busy,
    // Endpoint halt control for the CDC engine
    output reg                     ep_halt_set,
    output reg                     ep_halt_clr,
    output reg  [3:0]              ep_halt_addr,
    // Debug register file
    input  wire [31:0]             debug_in0,
    input  wire [31:0]             debug_in1,
    input  wire [31:0]             debug_in2,
    input  wire [31:0]             debug_in3,
    input  wire [31:0]             debug_in4,
    input  wire [31:0]             debug_in5,
    input  wire [31:0]             debug_in6,
    input  wire [31:0]             debug_in7,
    output reg  [31:0]             debug_scratch,
    // Status / instrumentation
    output reg                     configured,
    output reg  [6:0]              dev_addr,
    output reg  [3:0]              ep0_state_dbg,
    output reg  [15:0]             rx_packet_count,
    output reg  [15:0]             tx_packet_count,
    output reg  [15:0]             error_count
);
    localparam [3:0] PID_OUT   = 4'h1, PID_IN    = 4'h9, PID_SETUP = 4'hd;
    localparam [3:0] PID_DATA0 = 4'h3, PID_DATA1 = 4'hb;
    localparam [3:0] PID_ACK   = 4'h2, PID_NAK   = 4'ha, PID_STALL = 4'he;

    localparam [3:0] E_IDLE = 0, E_SETUP_DATA = 1, E_DECODE = 2, E_ACK_TX = 3,
                     E_IN_TX = 4, E_IN_ACK = 5, E_OUT_DATA = 6;

    reg [3:0]  state, after_ack;

    // ------------------------------------------------------------------
    // Last SETUP packet and decoded fields
    // ------------------------------------------------------------------
    reg [63:0] setup_data;

    // ------------------------------------------------------------------
    // Response buffer (flat, byte i at resp_data[8*i +: 8])
    // ------------------------------------------------------------------
    reg [8*128-1:0] resp_data;
    reg [7:0]       resp_len, resp_sent, chunk_len;
    reg             in_data_pending, status_out_pending;
    reg             out_data_pending, status_in_pending, stall_pending;
    reg             line_coding_pending;
    reg             data_toggle;
    reg             last_was_status;
    reg [31:0]      new_addr_word;
    reg [7:0]       new_config;

    // CDC line state.
    reg [31:0]      line_rate;
    reg [7:0]       line_char_format;
    reg [7:0]       line_parity;
    reg [7:0]       line_data_bits;
    reg [15:0]      control_line_state;

    // ------------------------------------------------------------------
    // Transmitter
    // ------------------------------------------------------------------
    reg        tx_start;
    reg [1:0]  tx_kind;
    reg [3:0]  tx_pid;
    reg [10:0] tx_fields;
    reg [6:0]  tx_len;
    reg [6:0]  tx_offset;
    wire [6:0] tx_data_addr;
    wire [7:0] tx_data_byte;
    wire       tx_done;

    wire [7:0] tx_index = tx_offset + tx_data_addr;

    assign tx_data_byte = resp_data[8*tx_index +: 8];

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
        .done         (tx_done),
        .serial_tx    (serial_tx)
    );

    // ------------------------------------------------------------------
    // ASCII string constants (char i at [8*(LEN-1-i) +: 8])
    // ------------------------------------------------------------------
    localparam [8*14-1:0] MANUFACTURER_STR = "OpenCode FPGA";
    localparam [8*27-1:0] PRODUCT_STR      = "ECP5 ULPI FPGA Debug Device";
    localparam [8*8-1:0]  SERIAL_STR       = "DBG-0001";

    // ------------------------------------------------------------------
    // Packet field helpers
    // ------------------------------------------------------------------
    wire [7:0] tok_lo = rx_data[7:0];
    wire [7:0] tok_hi = rx_data[15:8];
    wire [6:0] tok_addr = tok_lo[6:0];
    wire [3:0] tok_ep   = {tok_hi[2:0], tok_lo[7]};
    wire [3:0] rx_pid_n  = rx_pid[3:0];
    wire [6:0] rx_payload_len = (rx_len >= 7'd2) ? rx_len - 7'd2 : 7'd0;
    wire       rx_is_data = (rx_pid_n == PID_DATA0) || (rx_pid_n == PID_DATA1);

    wire [7:0] in_remaining = resp_len - resp_sent;
    wire [6:0] in_chunk = (in_remaining > 8'd64) ? 7'd64 : in_remaining[6:0];

    function [7:0] min_len(input [15:0] wl, input [7:0] dl);
        min_len = (wl < {8'b0, dl}) ? wl[7:0] : dl;
    endfunction

    integer i;

    // ------------------------------------------------------------------
    // Control state machine
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (!reset_n) begin
            state             <= E_IDLE;
            after_ack         <= E_IDLE;
            setup_data        <= 0;
            resp_data         <= 0;
            resp_len          <= 0;
            resp_sent         <= 0;
            chunk_len         <= 0;
            in_data_pending   <= 0;
            status_out_pending <= 0;
            out_data_pending  <= 0;
            status_in_pending <= 0;
            stall_pending     <= 0;
            line_coding_pending <= 0;
            data_toggle       <= 1;
            last_was_status   <= 0;
            new_addr_word     <= 0;
            new_config        <= 0;
            dev_addr          <= 0;
            configured        <= 0;
            debug_scratch     <= 0;
            line_rate         <= 32'd115200;
            line_char_format  <= 8'd0;
            line_parity       <= 8'd0;
            line_data_bits    <= 8'd8;
            control_line_state <= 16'd0;
            rx_packet_count   <= 0;
            tx_packet_count   <= 0;
            error_count       <= 0;
            tx_start            <= 0;
            tx_kind           <= 0;
            tx_pid            <= 0;
            tx_fields         <= 0;
            tx_len            <= 0;
            tx_offset         <= 0;
            ep_halt_set       <= 0;
            ep_halt_clr       <= 0;
            ep_halt_addr      <= 0;
            ep0_state_dbg     <= E_IDLE;
        end else begin
            tx_start        <= 1'b0;
            ep_halt_set   <= 1'b0;
            ep_halt_clr   <= 1'b0;
            ep0_state_dbg <= state;

            if (bus_reset) begin
                state              <= E_IDLE;
                after_ack          <= E_IDLE;
                resp_len           <= 0;
                resp_sent          <= 0;
                in_data_pending    <= 0;
                status_out_pending <= 0;
                out_data_pending   <= 0;
                status_in_pending  <= 0;
                stall_pending      <= 0;
                line_coding_pending <= 0;
                data_toggle        <= 1'b1;
                last_was_status    <= 0;
                dev_addr           <= 0;
                configured         <= 0;
                new_config         <= 0;
                error_count        <= 0;
                line_rate          <= 32'd115200;
                line_char_format   <= 8'd0;
                line_parity        <= 8'd0;
                line_data_bits     <= 8'd8;
                control_line_state <= 16'd0;
            end else begin
                case (state)
                    // ----------------------------------------------
                    E_IDLE: begin
                        if (rx_end) begin
                            rx_packet_count <= rx_packet_count + 1'b1;
                            if (!rx_pid_ok) begin
                                error_count <= error_count + 1'b1;
                            end else if (rx_pid_n == PID_SETUP &&
                                         tok_addr == dev_addr && tok_ep == 0 &&
                                         rx_crc_ok) begin
                                state <= E_SETUP_DATA;
                            end else if (rx_pid_n == PID_IN &&
                                         tok_addr == dev_addr && tok_ep == 0) begin
                                if (in_data_pending) begin
                                    tx_offset      <= resp_sent;
                                    tx_len         <= in_chunk;
                                    chunk_len      <= {1'b0, in_chunk};
                                    tx_kind        <= 1'b1;
                                    tx_pid         <= data_toggle ? PID_DATA1 : PID_DATA0;
                                    tx_start         <= 1'b1;
                                    last_was_status <= 1'b0;
                                    state          <= E_IN_TX;
                                end else if (status_in_pending) begin
                                    tx_offset       <= 0;
                                    tx_len          <= 0;
                                    tx_kind         <= 1'b1;
                                    tx_pid          <= PID_DATA1;
                                    tx_start          <= 1'b1;
                                    last_was_status <= 1'b1;
                                    state           <= E_IN_TX;
                                end else if (stall_pending) begin
                                    tx_kind     <= 2'b10;
                                    tx_pid      <= PID_STALL;
                                    tx_len      <= 0;
                                    tx_start      <= 1'b1;
                                    after_ack   <= E_IDLE;
                                    state       <= E_ACK_TX;
                                    stall_pending <= 0;
                                end else begin
                                    tx_kind   <= 2'b10;
                                    tx_pid    <= PID_NAK;
                                    tx_len    <= 0;
                                    tx_start    <= 1'b1;
                                    after_ack <= E_IDLE;
                                    state     <= E_ACK_TX;
                                end
                            end else if (rx_pid_n == PID_OUT &&
                                         tok_addr == dev_addr && tok_ep == 0) begin
                                if (out_data_pending || status_out_pending ||
                                    line_coding_pending)
                                    state <= E_OUT_DATA;
                            end
                        end
                    end
                    // ----------------------------------------------
                    E_SETUP_DATA: begin
                        if (rx_end) begin
                            if (rx_is_data && rx_pid_n == PID_DATA0 &&
                                rx_crc_ok && rx_pid_ok &&
                                rx_payload_len == 7'd8) begin
                                setup_data <= rx_data[63:0];
                                tx_kind    <= 2'b10;
                                tx_pid     <= PID_ACK;
                                tx_len     <= 0;
                                tx_start     <= 1'b1;
                                after_ack  <= E_DECODE;
                                state      <= E_ACK_TX;
                            end else begin
                                error_count <= error_count + 1'b1;
                                state       <= E_IDLE;
                            end
                        end
                    end
                    // ----------------------------------------------
                    E_DECODE: begin
                        in_data_pending    <= 1'b0;
                        status_out_pending <= 1'b0;
                        out_data_pending   <= 1'b0;
                        status_in_pending  <= 1'b0;
                        stall_pending      <= 1'b0;
                        line_coding_pending <= 1'b0;
                        resp_sent          <= 0;
                        resp_len           <= 0;
                        data_toggle        <= 1'b1;

                        if (setup_data[6:5] == 2'b00) begin
                            // Standard request
                            case (setup_data[15:8])
                                8'h06: begin // GET_DESCRIPTOR
                                    case (setup_data[31:24])
                                        8'h01: begin // device
                                            resp_data[8*0 +: 8] <= 8'd18;
                                            resp_data[8*1 +: 8] <= 8'h01;
                                            resp_data[8*2 +: 8] <= 8'h00;
                                            resp_data[8*3 +: 8] <= 8'h02;
                                            // CDC-ACM: class 02 / subclass 02 at the device
                                            // level is what the Windows inbox serial driver
                                            // (usbser) binds to without an INF.
                                            resp_data[8*4 +: 8] <= VENDOR_IF ? 8'h00 : 8'h02;
                                            resp_data[8*5 +: 8] <= VENDOR_IF ? 8'h00 : 8'h02;
                                            resp_data[8*6 +: 8] <= 8'h00;
                                            resp_data[8*7 +: 8] <= 8'd64;
                                            resp_data[8*8 +: 8] <= ID_VENDOR[7:0];
                                            resp_data[8*9 +: 8] <= ID_VENDOR[15:8];
                                            resp_data[8*10 +: 8] <= ID_PRODUCT[7:0];
                                            resp_data[8*11 +: 8] <= ID_PRODUCT[15:8];
                                            resp_data[8*12 +: 8] <= 8'h00;
                                            resp_data[8*13 +: 8] <= 8'h02;
                                            resp_data[8*14 +: 8] <= 8'd1;
                                            resp_data[8*15 +: 8] <= 8'd2;
                                            resp_data[8*16 +: 8] <= 8'h00;
                                            resp_data[8*17 +: 8] <= 8'd1;
                                            resp_len <= min_len(setup_data[63:48], 8'd18);
                                            in_data_pending <= (setup_data[63:48] != 16'd0);
                                            status_in_pending <= (setup_data[63:48] == 16'd0);
                                        end
                                        8'h02: begin // configuration
                                            if (VENDOR_IF) begin
                                                // Configuration descriptor, 9 bytes.
                                                resp_data[8*0 +: 8] <= 8'd9;
                                                resp_data[8*1 +: 8] <= 8'h02;
                                                resp_data[8*2 +: 8] <= 8'd32;  // wTotalLength
                                                resp_data[8*3 +: 8] <= 8'd0;
                                                resp_data[8*4 +: 8] <= 8'd1;   // bNumInterfaces
                                                resp_data[8*5 +: 8] <= 8'd1;   // bConfigurationValue
                                                resp_data[8*6 +: 8] <= 8'd0;
                                                resp_data[8*7 +: 8] <= 8'h80;
                                                resp_data[8*8 +: 8] <= 8'd50;  // 100 mA
                                                // Vendor-specific interface 0.
                                                resp_data[8*9 +: 8]  <= 8'd9;
                                                resp_data[8*10 +: 8] <= 8'h04;
                                                resp_data[8*11 +: 8] <= 8'd0;
                                                resp_data[8*12 +: 8] <= 8'd0;
                                                resp_data[8*13 +: 8] <= 8'd2;  // two endpoints
                                                resp_data[8*14 +: 8] <= 8'hFF; // vendor specific
                                                resp_data[8*15 +: 8] <= 8'h00;
                                                resp_data[8*16 +: 8] <= 8'h00;
                                                resp_data[8*17 +: 8] <= 8'd0;
                                                // Bulk OUT endpoint 1.
                                                resp_data[8*18 +: 8] <= 8'd7;
                                                resp_data[8*19 +: 8] <= 8'h05;
                                                resp_data[8*20 +: 8] <= 8'h01;
                                                resp_data[8*21 +: 8] <= 8'h02;
                                                resp_data[8*22 +: 8] <= 8'd64;
                                                resp_data[8*23 +: 8] <= 8'd0;
                                                resp_data[8*24 +: 8] <= 8'd0;
                                                // Bulk IN endpoint 2.
                                                resp_data[8*25 +: 8] <= 8'd7;
                                                resp_data[8*26 +: 8] <= 8'h05;
                                                resp_data[8*27 +: 8] <= 8'h82;
                                                resp_data[8*28 +: 8] <= 8'h02;
                                                resp_data[8*29 +: 8] <= 8'd64;
                                                resp_data[8*30 +: 8] <= 8'd0;
                                                resp_data[8*31 +: 8] <= 8'd0;
                                                resp_len <=
                                                    min_len(setup_data[63:48], 8'd32);
                                            end else begin
                                            // Configuration descriptor, 9 bytes.
                                            resp_data[8*0 +: 8] <= 8'd9;
                                            resp_data[8*1 +: 8] <= 8'h02;
                                            resp_data[8*2 +: 8] <= 8'd67;  // wTotalLength
                                            resp_data[8*3 +: 8] <= 8'd0;
                                            resp_data[8*4 +: 8] <= 8'd2;   // bNumInterfaces
                                            resp_data[8*5 +: 8] <= 8'd1;   // bConfigurationValue
                                            resp_data[8*6 +: 8] <= 8'd0;
                                            resp_data[8*7 +: 8] <= 8'h80;
                                            resp_data[8*8 +: 8] <= 8'd50;  // 100 mA
                                            // Communication interface 0.
                                            resp_data[8*9 +: 8]  <= 8'd9;
                                            resp_data[8*10 +: 8] <= 8'h04;
                                            resp_data[8*11 +: 8] <= 8'd0;
                                            resp_data[8*12 +: 8] <= 8'd0;
                                            resp_data[8*13 +: 8] <= 8'd1;  // one endpoint
                                            resp_data[8*14 +: 8] <= 8'h02; // CDC
                                            resp_data[8*15 +: 8] <= 8'h02; // ACM
                                            resp_data[8*16 +: 8] <= 8'h01; // AT commands
                                            resp_data[8*17 +: 8] <= 8'd0;
                                            // Header functional descriptor.
                                            resp_data[8*18 +: 8] <= 8'd5;
                                            resp_data[8*19 +: 8] <= 8'h24;
                                            resp_data[8*20 +: 8] <= 8'h00;
                                            resp_data[8*21 +: 8] <= 8'h10;
                                            resp_data[8*22 +: 8] <= 8'h01;
                                            // Call management functional descriptor.
                                            resp_data[8*23 +: 8] <= 8'd5;
                                            resp_data[8*24 +: 8] <= 8'h24;
                                            resp_data[8*25 +: 8] <= 8'h01;
                                            resp_data[8*26 +: 8] <= 8'h00;
                                            resp_data[8*27 +: 8] <= 8'd1;
                                            // ACM functional descriptor.
                                            resp_data[8*28 +: 8] <= 8'd4;
                                            resp_data[8*29 +: 8] <= 8'h24;
                                            resp_data[8*30 +: 8] <= 8'h02;
                                            resp_data[8*31 +: 8] <= 8'h02;
                                            // Union functional descriptor.
                                            resp_data[8*32 +: 8] <= 8'd5;
                                            resp_data[8*33 +: 8] <= 8'h24;
                                            resp_data[8*34 +: 8] <= 8'h06;
                                            resp_data[8*35 +: 8] <= 8'd0;
                                            resp_data[8*36 +: 8] <= 8'd1;
                                            // Notification interrupt IN endpoint 3.
                                            resp_data[8*37 +: 8] <= 8'd7;
                                            resp_data[8*38 +: 8] <= 8'h05;
                                            resp_data[8*39 +: 8] <= 8'h83;
                                            resp_data[8*40 +: 8] <= 8'h03;
                                            resp_data[8*41 +: 8] <= 8'd16;
                                            resp_data[8*42 +: 8] <= 8'd0;
                                            resp_data[8*43 +: 8] <= 8'd16;
                                            // Data interface 1.
                                            resp_data[8*44 +: 8] <= 8'd9;
                                            resp_data[8*45 +: 8] <= 8'h04;
                                            resp_data[8*46 +: 8] <= 8'd1;
                                            resp_data[8*47 +: 8] <= 8'd0;
                                            resp_data[8*48 +: 8] <= 8'd2;  // two endpoints
                                            resp_data[8*49 +: 8] <= 8'h0A; // CDC data
                                            resp_data[8*50 +: 8] <= 8'd0;
                                            resp_data[8*51 +: 8] <= 8'd0;
                                            resp_data[8*52 +: 8] <= 8'd0;
                                            // Bulk OUT endpoint 1.
                                            resp_data[8*53 +: 8] <= 8'd7;
                                            resp_data[8*54 +: 8] <= 8'h05;
                                            resp_data[8*55 +: 8] <= 8'h01;
                                            resp_data[8*56 +: 8] <= 8'h02;
                                            resp_data[8*57 +: 8] <= 8'd64;
                                            resp_data[8*58 +: 8] <= 8'd0;
                                            resp_data[8*59 +: 8] <= 8'd0;
                                            // Bulk IN endpoint 2.
                                            resp_data[8*60 +: 8] <= 8'd7;
                                            resp_data[8*61 +: 8] <= 8'h05;
                                            resp_data[8*62 +: 8] <= 8'h82;
                                            resp_data[8*63 +: 8] <= 8'h02;
                                            resp_data[8*64 +: 8] <= 8'd64;
                                            resp_data[8*65 +: 8] <= 8'd0;
                                            resp_data[8*66 +: 8] <= 8'd0;
                                            resp_len <= min_len(setup_data[63:48], 8'd67);
                                            end
                                            in_data_pending <= (setup_data[63:48] != 16'd0);
                                            status_in_pending <= (setup_data[63:48] == 16'd0);
                                        end
                                        8'h03: begin // string
                                            case (setup_data[23:16])
                                                8'h00: begin
                                                    resp_data[8*0 +: 8] <= 8'd4;
                                                    resp_data[8*1 +: 8] <= 8'h03;
                                                    resp_data[8*2 +: 8] <= 8'h09;
                                                    resp_data[8*3 +: 8] <= 8'h04;
                                                    resp_len <= min_len(setup_data[63:48], 8'd4);
                                                    in_data_pending <= (setup_data[63:48] != 16'd0);
                                                    status_in_pending <= (setup_data[63:48] == 16'd0);
                                                end
                                                8'h01: begin
                                                    for (i = 0; i < 14; i = i + 1) begin
                                                        resp_data[8*(2+2*i) +: 8] <=
                                                            MANUFACTURER_STR[8*(13-i) +: 8];
                                                        resp_data[8*(3+2*i) +: 8] <= 8'h00;
                                                    end
                                                    resp_data[8*0 +: 8] <= 8'd30;
                                                    resp_data[8*1 +: 8] <= 8'h03;
                                                    resp_len <= min_len(setup_data[63:48], 8'd30);
                                                    in_data_pending <= (setup_data[63:48] != 16'd0);
                                                    status_in_pending <= (setup_data[63:48] == 16'd0);
                                                end
                                                8'h02: begin
                                                    for (i = 0; i < 27; i = i + 1) begin
                                                        resp_data[8*(2+2*i) +: 8] <=
                                                            PRODUCT_STR[8*(26-i) +: 8];
                                                        resp_data[8*(3+2*i) +: 8] <= 8'h00;
                                                    end
                                                    resp_data[8*0 +: 8] <= 8'd56;
                                                    resp_data[8*1 +: 8] <= 8'h03;
                                                    resp_len <= min_len(setup_data[63:48], 8'd56);
                                                    in_data_pending <= (setup_data[63:48] != 16'd0);
                                                    status_in_pending <= (setup_data[63:48] == 16'd0);
                                                end
                                                8'h03: begin
                                                    for (i = 0; i < 8; i = i + 1) begin
                                                        resp_data[8*(2+2*i) +: 8] <=
                                                            SERIAL_STR[8*(7-i) +: 8];
                                                        resp_data[8*(3+2*i) +: 8] <= 8'h00;
                                                    end
                                                    resp_data[8*0 +: 8] <= 8'd18;
                                                    resp_data[8*1 +: 8] <= 8'h03;
                                                    resp_len <= min_len(setup_data[63:48], 8'd18);
                                                    in_data_pending <= (setup_data[63:48] != 16'd0);
                                                    status_in_pending <= (setup_data[63:48] == 16'd0);
                                                end
                                                default: begin
                                                    stall_pending <= 1'b1;
                                                end
                                            endcase
                                        end
                                        default: stall_pending <= 1'b1;
                                    endcase
                                end
                                8'h05: begin // SET_ADDRESS
                                    new_addr_word <= {25'b0, setup_data[22:16]};
                                    status_in_pending <= 1'b1;
                                end
                                8'h09: begin // SET_CONFIGURATION
                                    new_config <= setup_data[23:16];
                                    status_in_pending <= 1'b1;
                                end
                                8'h00: begin // GET_STATUS
                                    resp_data[8*0 +: 8] <= 8'h00;
                                    resp_data[8*1 +: 8] <= 8'h00;
                                    resp_len <= min_len(setup_data[63:48], 8'd2);
                                    in_data_pending <= (setup_data[63:48] != 16'd0);
                                    status_in_pending <= (setup_data[63:48] == 16'd0);
                                end
                                8'h01: begin // CLEAR_FEATURE
                                    if (setup_data[23:16] == 8'h00 &&
                                        setup_data[35:32] != 4'd0) begin
                                        ep_halt_clr  <= 1'b1;
                                        ep_halt_addr <= setup_data[35:32];
                                    end
                                    status_in_pending <= 1'b1;
                                end
                                8'h03: begin // SET_FEATURE
                                    if (setup_data[23:16] == 8'h00 &&
                                        setup_data[35:32] != 4'd0) begin
                                        ep_halt_set  <= 1'b1;
                                        ep_halt_addr <= setup_data[35:32];
                                    end
                                    status_in_pending <= 1'b1;
                                end
                                8'h08: begin // GET_CONFIGURATION
                                    resp_data[8*0 +: 8] <= configured ? 8'd1 : 8'd0;
                                    resp_len <= min_len(setup_data[63:48], 8'd1);
                                    in_data_pending <= (setup_data[63:48] != 16'd0);
                                    status_in_pending <= (setup_data[63:48] == 16'd0);
                                end
                                8'h0B: begin // SET_INTERFACE
                                    status_in_pending <= 1'b1;
                                end
                                default: stall_pending <= 1'b1;
                            endcase
                        end else if (setup_data[6:5] == 2'b01) begin
                            // Class request: CDC-ACM has several; the vendor
                            // interface defines none.
                            if (VENDOR_IF) begin
                                stall_pending <= 1'b1;
                            end else begin
                            case (setup_data[15:8])
                                8'h20, 8'h21: begin // SET_LINE_CODING (0x20) / GET_LINE_CODING (0x21)
                                    if (setup_data[7]) begin
                                        // GET_LINE_CODING (device-to-host)
                                        resp_data[8*0 +: 8] <= line_rate[7:0];
                                        resp_data[8*1 +: 8] <= line_rate[15:8];
                                        resp_data[8*2 +: 8] <= line_rate[23:16];
                                        resp_data[8*3 +: 8] <= line_rate[31:24];
                                        resp_data[8*4 +: 8] <= line_char_format;
                                        resp_data[8*5 +: 8] <= line_parity;
                                        resp_data[8*6 +: 8] <= line_data_bits;
                                        resp_len <= min_len(setup_data[63:48], 8'd7);
                                        in_data_pending <= (setup_data[63:48] != 16'd0);
                                        status_in_pending <= (setup_data[63:48] == 16'd0);
                                    end else if (setup_data[63:48] == 16'd0) begin
                                        status_in_pending <= 1'b1;
                                    end else begin
                                        // SET_LINE_CODING (7-byte OUT data)
                                        line_coding_pending <= 1'b1;
                                    end
                                end
                                8'h22: begin // SET_CONTROL_LINE_STATE
                                    control_line_state <= setup_data[31:16];
                                    status_in_pending <= 1'b1;
                                end
                                default: stall_pending <= 1'b1;
                            endcase
                            end
                        end else if (setup_data[6:5] == 2'b10) begin
                            // Vendor request
                            case (setup_data[15:8])
                                8'h01: begin // read scratch register
                                    resp_data[8*0 +: 8] <= debug_scratch[7:0];
                                    resp_data[8*1 +: 8] <= debug_scratch[15:8];
                                    resp_data[8*2 +: 8] <= debug_scratch[23:16];
                                    resp_data[8*3 +: 8] <= debug_scratch[31:24];
                                    resp_len <= min_len(setup_data[63:48], 8'd4);
                                    in_data_pending <= (setup_data[63:48] != 16'd0);
                                    status_in_pending <= (setup_data[63:48] == 16'd0);
                                end
                                8'h02: begin // write scratch
                                    out_data_pending <= 1'b1;
                                end
                                8'h03: begin // read the four debug inputs
                                    resp_data[8*0  +: 8] <= debug_in0[7:0];
                                    resp_data[8*1  +: 8] <= debug_in0[15:8];
                                    resp_data[8*2  +: 8] <= debug_in0[23:16];
                                    resp_data[8*3  +: 8] <= debug_in0[31:24];
                                    resp_data[8*4  +: 8] <= debug_in1[7:0];
                                    resp_data[8*5  +: 8] <= debug_in1[15:8];
                                    resp_data[8*6  +: 8] <= debug_in1[23:16];
                                    resp_data[8*7  +: 8] <= debug_in1[31:24];
                                    resp_data[8*8  +: 8] <= debug_in2[7:0];
                                    resp_data[8*9  +: 8] <= debug_in2[15:8];
                                    resp_data[8*10 +: 8] <= debug_in2[23:16];
                                    resp_data[8*11 +: 8] <= debug_in2[31:24];
                                    resp_data[8*12 +: 8] <= debug_in3[7:0];
                                    resp_data[8*13 +: 8] <= debug_in3[15:8];
                                    resp_data[8*14 +: 8] <= debug_in3[23:16];
                                    resp_data[8*15 +: 8] <= debug_in3[31:24];
                                    resp_len <= min_len(setup_data[63:48], 8'd16);
                                    in_data_pending <= (setup_data[63:48] != 16'd0);
                                    status_in_pending <= (setup_data[63:48] == 16'd0);
                                end
                                8'h04: begin // read the four link/session inputs
                                    resp_data[8*0  +: 8] <= debug_in4[7:0];
                                    resp_data[8*1  +: 8] <= debug_in4[15:8];
                                    resp_data[8*2  +: 8] <= debug_in4[23:16];
                                    resp_data[8*3  +: 8] <= debug_in4[31:24];
                                    resp_data[8*4  +: 8] <= debug_in5[7:0];
                                    resp_data[8*5  +: 8] <= debug_in5[15:8];
                                    resp_data[8*6  +: 8] <= debug_in5[23:16];
                                    resp_data[8*7  +: 8] <= debug_in5[31:24];
                                    resp_data[8*8  +: 8] <= debug_in6[7:0];
                                    resp_data[8*9  +: 8] <= debug_in6[15:8];
                                    resp_data[8*10 +: 8] <= debug_in6[23:16];
                                    resp_data[8*11 +: 8] <= debug_in6[31:24];
                                    resp_data[8*12 +: 8] <= debug_in7[7:0];
                                    resp_data[8*13 +: 8] <= debug_in7[15:8];
                                    resp_data[8*14 +: 8] <= debug_in7[23:16];
                                    resp_data[8*15 +: 8] <= debug_in7[31:24];
                                    resp_len <= min_len(setup_data[63:48], 8'd16);
                                    in_data_pending <= (setup_data[63:48] != 16'd0);
                                    status_in_pending <= (setup_data[63:48] == 16'd0);
                                end
                                default: begin
                                    // Any other vendor request is answered, not stalled, so
                                    // that WCH's CH343 serial driver will start this port when
                                    // it reports that chip's id (a MAKCU's): on start-up the
                                    // driver reads 8 bytes with request 0x5F (byte 0 the chip's
                                    // version, byte 1 its type) and then sets the line format
                                    // (0xA1) and the modem lines (0xA4) with no data.  A read
                                    // gets up to 8 bytes, zero but for those two; a write with
                                    // no data is acknowledged; its values mean nothing here.
                                    if (setup_data[7]) begin
                                        resp_data[8*0 +: 64] <= 64'd0;
                                        if (setup_data[15:8] == 8'h5F) begin
                                            resp_data[8*0 +: 8] <= CH343_VERSION;
                                            resp_data[8*1 +: 8] <= CH343_TYPE;
                                        end
                                        resp_len <= min_len(setup_data[63:48], 8'd8);
                                        in_data_pending <= (setup_data[63:48] != 16'd0);
                                        status_in_pending <= (setup_data[63:48] == 16'd0);
                                    end else if (setup_data[63:48] == 16'd0) begin
                                        status_in_pending <= 1'b1;
                                    end else begin
                                        stall_pending <= 1'b1;
                                    end
                                end
                            endcase
                        end else begin
                            stall_pending <= 1'b1;
                        end
                        state <= E_IDLE;
                    end
                    // ----------------------------------------------
                    E_ACK_TX: begin
                        if (tx_done && !tx_start) begin
                            tx_packet_count <= tx_packet_count + 1'b1;
                            state <= after_ack;
                        end
                    end
                    // ----------------------------------------------
                    E_IN_TX: begin
                        if (tx_done && !tx_start) begin
                            tx_packet_count <= tx_packet_count + 1'b1;
                            state <= E_IN_ACK;
                        end
                    end
                    // ----------------------------------------------
                    E_IN_ACK: begin
                        if (rx_end) begin
                            if (rx_pid_n == PID_ACK && rx_pid_ok && rx_crc_ok) begin
                                if (last_was_status) begin
                                    dev_addr          <= new_addr_word[6:0];
                                    configured        <= (new_config != 0);
                                    status_in_pending <= 1'b0;
                                    state             <= E_IDLE;
                                end else begin
                                    resp_sent <= resp_sent + chunk_len;
                                    data_toggle <= ~data_toggle;
                                    if (resp_sent + chunk_len >= resp_len) begin
                                        in_data_pending    <= 1'b0;
                                        status_out_pending <= 1'b1;
                                    end
                                    state <= E_IDLE;
                                end
                            end
                        end
                    end
                    // ----------------------------------------------
                    E_OUT_DATA: begin
                        if (rx_end) begin
                            if (rx_is_data && rx_crc_ok && rx_pid_ok) begin
                                if (status_out_pending) begin
                                    if (rx_payload_len == 0 && rx_pid_n == PID_DATA1) begin
                                        status_out_pending <= 1'b0;
                                        tx_kind   <= 2'b10;
                                        tx_pid    <= PID_ACK;
                                        tx_len    <= 0;
                                        tx_start    <= 1'b1;
                                        after_ack <= E_IDLE;
                                        state     <= E_ACK_TX;
                                    end else begin
                                        error_count <= error_count + 1'b1;
                                    end
                                end else if (line_coding_pending) begin
                                    if (rx_payload_len == 7'd7) begin
                                        line_rate        <= {rx_data[8*3 +: 8],
                                                             rx_data[8*2 +: 8],
                                                             rx_data[8*1 +: 8],
                                                             rx_data[8*0 +: 8]};
                                        line_char_format <= rx_data[8*4 +: 8];
                                        line_parity      <= rx_data[8*5 +: 8];
                                        line_data_bits   <= rx_data[8*6 +: 8];
                                        line_coding_pending <= 1'b0;
                                        status_in_pending   <= 1'b1;
                                        tx_kind   <= 2'b10;
                                        tx_pid    <= PID_ACK;
                                        tx_len    <= 0;
                                        tx_start    <= 1'b1;
                                        after_ack <= E_IDLE;
                                        state     <= E_ACK_TX;
                                    end else begin
                                        error_count <= error_count + 1'b1;
                                    end
                                end else if (out_data_pending) begin
                                    debug_scratch <= {
                                        rx_data[8*3 +: 8], rx_data[8*2 +: 8],
                                        rx_data[8*1 +: 8], rx_data[8*0 +: 8]};
                                    out_data_pending  <= 1'b0;
                                    status_in_pending <= 1'b1;
                                    tx_kind   <= 2'b10;
                                    tx_pid    <= PID_ACK;
                                    tx_len    <= 0;
                                    tx_start    <= 1'b1;
                                    after_ack <= E_IDLE;
                                    state     <= E_ACK_TX;
                                end
                            end else begin
                                error_count <= error_count + 1'b1;
                                state <= E_IDLE;
                            end
                        end
                    end
                    // ----------------------------------------------
                    default: state <= E_IDLE;
                endcase
            end
        end
    end
endmodule
