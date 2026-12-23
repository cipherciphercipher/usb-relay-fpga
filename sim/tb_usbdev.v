// tb_usbdev.v  -  simulation wrapper for the USB serial-port device (rtl/usbdev/).
//
// The device sits behind the kernel's pin words the same way the relay does, so the PHY
// model (ulpi_phy.py) and the host model (usbhost.py) can be used on it unchanged:
//
//   pins_in  [9:0]   {nxt, dir, data[7:0]} from the PHY model
//   pins_out [16:0]  {stp, data_oe[7:0], data_o[7:0]} to the PHY model
//   pins_out [17]    a byte from the PC is waiting      [25:18] that byte
//   pins_out [26]    room for a byte to the PC          [27] configured   [28] PHY set up
//   pins_out [34]    PHY reset (active high)
//
// The byte stream is looped back: every byte the PC writes comes back to the PC.  That
// exercises both bulk endpoints and the back-pressure between them without the test
// having to move bytes itself.

`default_nettype none

module tb_usbdev (
    input  wire        clk60,
    input  wire        clk_fast,        // not used: the device runs on the 60 MHz clock alone
    input  wire        rst,
    input  wire [31:0] pins_in,
    output wire [63:0] pins_out
);
    wire [7:0] o, oe, rx_data;
    wire       stp, phy_reset_n, ready, configured, rx_valid, tx_ready;

    usb_debug_device #(.SWAP_DPDM(1), .VENDOR_IF(0)) u_dev (
        .clk(clk60), .reset_n(~rst),
        .ulpi_data_i(pins_in[7:0]), .ulpi_data_o(o), .ulpi_data_oe(oe),
        .ulpi_dir(pins_in[8]), .ulpi_nxt(pins_in[9]), .ulpi_stp(stp),
        .phy_reset_n(phy_reset_n), .ready(ready), .serial_active(),
        .debug_in0(32'd0), .debug_in1(32'd0), .debug_in2(32'd0), .debug_in3(32'd0),
        .debug_in4(32'd0), .debug_in5(32'd0), .debug_in6(32'd0), .debug_in7(32'd0),
        .debug_scratch(),
        .line_state(), .ep0_state(), .configured(configured), .dev_addr(),
        .rx_packets(), .tx_packets(), .error_count(),
        .cdc_rx_valid(rx_valid), .cdc_rx_data(rx_data), .cdc_rx_ready(tx_ready),
        .cdc_tx_valid(rx_valid), .cdc_tx_data(rx_data), .cdc_tx_ready(tx_ready)
    );

    assign pins_out = {29'd0, ~phy_reset_n, 5'd0, ready, configured, tx_ready,
                       rx_data, rx_valid, stp, oe, o};

    wire unused = &{1'b0, clk_fast, pins_in[31:10]};
endmodule

`default_nettype wire
