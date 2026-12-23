`timescale 1ns/1ps

// Self-contained USB 2.0 full-speed debug device on one USB3343 PHY.
//
// The PHY is brought up by usb3343_port in 6-pin serial mode (FS
// transceiver, peripheral role, D+ pull-up) and driven by a minimal device
// controller: usb_fs_rx, an endpoint demultiplexer, usb_debug_ep0 (control)
// and usb_cdc_acm (bulk/interrupt data endpoints), each with its own
// usb_fs_tx and a priority mux on the serial transmit pins.
//
// The debug scratch register is exported through vendor IN request
// bRequest=0x01 (four little-endian bytes); vendor OUT bRequest=0x02 writes
// it.  The debug_in0..3 ports remain for board-level instrumentation.
//
// The CDC-ACM function exposes a byte-stream port (rx_valid/rx_data and
// tx_valid/tx_data/tx_ready) on usb_cdc_acm for a MAKCU protocol core.
//
// With VENDOR_IF = 1 the same bulk endpoints are described as one
// vendor-specific interface instead of CDC-ACM, so a libusb host (usbfs on
// Linux) can claim it without a kernel driver.  The data engine is unchanged:
// EP1 OUT and EP2 IN still carry the byte stream.
module usb_debug_device #(
    parameter [15:0]  ID_VENDOR    = 16'h1209,
    parameter [15:0]  ID_PRODUCT   = 16'h0001,
    // Set on boards whose PHY DP/DM wiring is crossed (ULPI 0x39 = 0x06).
    parameter         SWAP_DPDM    = 0,
    // 0: CDC-ACM function.  1: vendor-specific interface (libusb friendly).
    parameter         VENDOR_IF    = 0,
    parameter integer CLKS_PER_BIT = 5,
    parameter integer RESET_CLKS   = 150,
    parameter integer MAX_BYTES    = 66
) (
    input  wire        clk,
    input  wire        reset_n,
    // USB3343 ULPI / serial pins
    input  wire [7:0]   ulpi_data_i,
    output wire [7:0]   ulpi_data_o,
    output wire [7:0]   ulpi_data_oe,
    input  wire        ulpi_dir,
    input  wire        ulpi_nxt,
    output wire        ulpi_stp,
    output wire        phy_reset_n,
    output wire        ready,
    output wire        serial_active,
    // Debug register file
    input  wire [31:0]  debug_in0,
    input  wire [31:0]  debug_in1,
    input  wire [31:0]  debug_in2,
    input  wire [31:0]  debug_in3,
    // Link/session diagnostics, vendor IN request 0x04.  Defaults keep
    // instantiations that only use the 0x03 readout unchanged.
    input  wire [31:0]  debug_in4,
    input  wire [31:0]  debug_in5,
    input  wire [31:0]  debug_in6,
    input  wire [31:0]  debug_in7,
    output wire [31:0]  debug_scratch,
    // Instrumentation
    output wire [1:0]   line_state,
    output wire [3:0]   ep0_state,
    output wire         configured,
    output wire [6:0]   dev_addr,
    output wire [15:0]  rx_packets,
    output wire [15:0]  tx_packets,
    output wire [15:0]  error_count,
    // CDC-ACM byte-stream port for a MAKCU protocol core.  The TX inputs
    // default to idle so instantiations that do not attach a core keep
    // elaborating unchanged.  cdc_rx_ready is the consumer's backpressure:
    // the endpoint NAKs while it is low instead of dropping bytes.
    output wire         cdc_rx_valid,
    output wire [7:0]   cdc_rx_data,
    input  wire         cdc_rx_ready,
    input  wire         cdc_tx_valid,
    input  wire [7:0]   cdc_tx_data,
    output wire         cdc_tx_ready
);
    wire [2:0] serial_tx;
    wire [2:0] serial_rx = ulpi_data_i[6:4];

    wire [1:0] port_line, port_event;
    wire       port_rx_cmd, port_ctl_done, port_dir_prev;

    assign phy_reset_n = reset_n;

    usb3343_port #(
        .DOWNSTREAM (0),
        .SWAP_DPDM  (SWAP_DPDM)
    ) port (
        .clk            (clk),
        .reset_n        (reset_n),
        .speed          (2'b01),        // full speed
        .dir            (ulpi_dir),
        .nxt            (ulpi_nxt),
        .data_i         (ulpi_data_i),
        .data_o         (ulpi_data_o),
        .data_oe        (ulpi_data_oe),
        .stp            (ulpi_stp),
        .ready          (ready),
        .dir_previous   (port_dir_prev),
        .hs_tx          (8'h00),
        .hs_stp         (1'b0),
        .serial_tx      (serial_tx),
        .force_serial   (1'b1),
        .serial_exit    (1'b0),
        .serial_active  (serial_active),
        .ctl_wr         (1'b0),
        .ctl_reg        (6'h00),
        .ctl_val        (8'h00),
        .ctl_done       (port_ctl_done),
        .line_state     (port_line),
        .rx_event       (port_event),
        .rx_cmd_valid   (port_rx_cmd)
    );

    wire [7:0] rx_pid;
    wire [6:0] rx_len;
    wire [MAX_BYTES*8-1:0] rx_data;
    wire       rx_end, rx_pid_ok, rx_crc_ok, rx_stuff_err;
    wire       pkt_byte_valid;
    wire [7:0] pkt_byte;
    wire       bus_reset, reset_active;

    usb_fs_rx #(
        .CLKS_PER_BIT (CLKS_PER_BIT),
        .RESET_CLKS   (RESET_CLKS),
        .MAX_BYTES    (MAX_BYTES)
    ) rx (
        .clk           (clk),
        .reset_n       (reset_n),
        .line          ({serial_rx[1], serial_rx[0]}),  // {DM, DP}
        .pkt_pid       (rx_pid),
        .pkt_len       (rx_len),
        .pkt_data      (rx_data),
        .pkt_end       (rx_end),
        .pkt_pid_ok    (rx_pid_ok),
        .pkt_crc_ok    (rx_crc_ok),
        .pkt_stuff_err (rx_stuff_err),
        .pkt_byte_valid(pkt_byte_valid),
        .pkt_byte       (pkt_byte),
        .bus_reset     (bus_reset),
        .reset_active  (reset_active),
        .line_state    (line_state)
    );

    // ------------------------------------------------------------------
    // Endpoint demultiplexer: EP0 gets control, EP1..3 go to the CDC engine.
    // ------------------------------------------------------------------
    wire ep0_rx_end, cdc_rx_end;

    usb_ep_demux #(
        .MAX_BYTES (MAX_BYTES)
    ) demux (
        .clk       (clk),
        .reset_n   (reset_n),
        .bus_reset (bus_reset),
        .dev_addr  (dev_addr),
        .rx_pid    (rx_pid),
        .rx_data   (rx_data),
        .rx_end    (rx_end),
        .ep0_end   (ep0_rx_end),
        .cdc_end   (cdc_rx_end)
    );

    // ------------------------------------------------------------------
    // Transmit arbitration: endpoint 0 has priority over the CDC engine.
    // Only one packet is on the wire at a time; an idle usb_fs_tx drives a
    // zero serial_tx, so the mux is safe between packets.
    // ------------------------------------------------------------------
    wire [2:0] ep0_serial_tx, cdc_serial_tx;
    wire       ep0_tx_busy, cdc_tx_busy;

    assign serial_tx = ep0_tx_busy ? ep0_serial_tx : cdc_serial_tx;

    // ------------------------------------------------------------------
    // Endpoint 0 (control)
    // ------------------------------------------------------------------
    wire ep_halt_set, ep_halt_clr;
    wire [3:0] ep_halt_addr;

    usb_debug_ep0 #(
        .ID_VENDOR    (ID_VENDOR),
        .ID_PRODUCT   (ID_PRODUCT),
        .VENDOR_IF    (VENDOR_IF),
        .MAX_BYTES    (MAX_BYTES),
        .CLKS_PER_BIT (CLKS_PER_BIT)
    ) ep0 (
        .clk              (clk),
        .reset_n          (reset_n),
        .bus_reset        (bus_reset),
        .rx_pid           (rx_pid),
        .rx_len           (rx_len),
        .rx_data          (rx_data),
        .rx_end           (ep0_rx_end),
        .rx_pid_ok        (rx_pid_ok),
        .rx_crc_ok        (rx_crc_ok),
        .serial_tx        (ep0_serial_tx),
        .tx_busy          (ep0_tx_busy),
        .ep_halt_set      (ep_halt_set),
        .ep_halt_clr      (ep_halt_clr),
        .ep_halt_addr     (ep_halt_addr),
        .debug_in0        (debug_in0),
        .debug_in1        (debug_in1),
        .debug_in2        (debug_in2),
        .debug_in3        (debug_in3),
        .debug_in4        (debug_in4),
        .debug_in5        (debug_in5),
        .debug_in6        (debug_in6),
        .debug_in7        (debug_in7),
        .debug_scratch    (debug_scratch),
        .configured       (configured),
        .dev_addr         (dev_addr),
        .ep0_state_dbg    (ep0_state),
        .rx_packet_count  (rx_packets),
        .tx_packet_count  (tx_packets),
        .error_count      (error_count)
    );

    // ------------------------------------------------------------------
    // CDC-ACM data endpoints
    // ------------------------------------------------------------------
    // Byte-stream port for a MAKCU or relay-control core, brought out to the
    // top-level ports.  cdc_rx_ready is driven by the consumer and applies
    // backpressure to the endpoint; cdc_tx_ready is the TX side's flow
    // control.

    usb_cdc_acm #(
        .MAX_BYTES    (MAX_BYTES),
        .IN_DEPTH     (128),
        .CLKS_PER_BIT (CLKS_PER_BIT)
    ) cdc (
        .clk           (clk),
        .reset_n       (reset_n),
        .bus_reset     (bus_reset),
        .configured    (configured),
        .rx_pid        (rx_pid),
        .rx_data       (rx_data),
        .rx_end        (cdc_rx_end),
        .rx_pid_ok     (rx_pid_ok),
        .rx_crc_ok     (rx_crc_ok),
        .pkt_byte_valid(pkt_byte_valid),
        .pkt_byte      (pkt_byte),
        .serial_tx     (cdc_serial_tx),
        .tx_busy       (cdc_tx_busy),
        .rx_valid      (cdc_rx_valid),
        .rx_data_out   (cdc_rx_data),
        .rx_ready      (cdc_rx_ready),
        .tx_valid      (cdc_tx_valid),
        .tx_data_in    (cdc_tx_data),
        .tx_ready      (cdc_tx_ready),
        .ep_halt_set   (ep_halt_set),
        .ep_halt_clr   (ep_halt_clr),
        .ep_halt_addr  (ep_halt_addr),
        .out_packets   (),
        .in_packets    (),
        .nak_count     (),
        .stall_count   ()
    );
endmodule
