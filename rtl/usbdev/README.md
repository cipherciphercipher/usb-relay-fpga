# rtl/usbdev: a full-speed USB serial-port device

The control link's connection to the second PC when it is a plain USB cable
(`syn/build.py --usb-port`): the FPGA is a USB device on its own PHY and shows up on the PC
as a serial port (CDC-ACM), with one byte stream each way.

These seven files come from another Cynthion relay project and are used here with its
author's permission. They are kept as close to the original as possible, so they do not
follow this project's style, and a fix made there can be carried over by comparing files.

| File | What it is |
|---|---|
| `usb_debug_device.sv` | top: the PHY port, the receiver, endpoint 0 and the serial-port endpoints |
| `usb3343_port.sv` | sets the USB3343 up over ULPI and puts it in 6-pin full-speed serial mode |
| `usb_fs_rx.sv`, `usb_fs_tx.sv` | full-speed receiver and transmitter, five 60 MHz clocks to the bit |
| `usb_ep_demux.sv` | token decoding: which endpoint a packet is for |
| `usb_debug_ep0.sv` | endpoint 0: descriptors, standard and serial-port class requests |
| `usb_cdc_acm.sv` | the serial port's bulk endpoints and their two FIFOs |

## Changed here

1. **Device descriptor class codes** (`usb_debug_ep0.sv`): class 02, subclass 02 at the
   device level in the serial-port variant. That is what the Windows inbox serial driver
   binds to without an INF (`USB\Class_02&SubClass_02`); with class 00 the PC needs a
   driver file.
2. **GET_LINE_CODING** (`usb_debug_ep0.sv`): answered on request 0x21. The original
   decoded it on 0x20 with the direction bit, so the real request stalled.
3. **DATA bus split** (`usb3343_port.sv`, `usb_debug_device.sv`): `data_i`, `data_o` and
   `data_oe` in place of one `inout` bus, because this project keeps its tri-state buffers
   at the top level and its simulation models need the three apart.
4. **No default values on input ports** (`usb_debug_device.sv`), so the files read as
   plain Verilog; every input is tied at the instance.

5. **Receive FIFO** (`usb_cdc_acm.sv`): 1024 bytes in block RAM (registered read, the
   head byte read a clock ahead), and a packet is taken whenever a whole one still fits.
   The original held 64 bytes and took a packet only when empty, so the reader could
   never be more than one packet behind the PC. A reader that waits between commands
   (this project's timed steps) then stood idle each time it ran empty, until the PC's
   next attempt at sending got through.
6. **Vendor requests** (`usb_debug_ep0.sv`): answered instead of stalled, so that WCH's
   CH343 driver can start the port when the build carries that chip's USB ID
   (`syn/build.py --usb-id`, parameters `CH343_VERSION` and `CH343_TYPE`). See
   docs/HARDWARE-BRINGUP.md.

## Known limits, as found in the original

- Endpoint 0 waits for ever for the PC's ACK after a data stage: a lost ACK holds control
  transfers up until the next bus reset.
- No VBUS sensing, suspend handling or soft disconnect: the pull-up goes on as soon as
  reset is released.
- If the PC never reads, the transmit FIFO (128 bytes) fills and stays full.
- Timing is tied to five clocks per bit: run it from the 60 MHz clock only.

Tests: `sim/test_usbdev.py` (the device on its own, behind the PHY model, with the
simulated PC from the relay tests).
