# Control link over a CH343 serial chip

**Status: built and tested in simulation; places and routes next to the relay. Never run
on hardware, never flashed.** On a board the control link has only run over the USB
command port instead (`syn/build.py --usb-port`, docs/HARDWARE-BRINGUP.md), which carries
the same bytes and needs no module.

The second PC talks to the FPGA through a CH343 USB-to-serial module, the chip MAKCU
devices use. To the PC it is an ordinary COM port, using the serial driver built into
Windows, so nothing is installed. To the FPGA it is a plain 3.3 V UART.

    second PC <--USB--> CH343 module <--UART, PMOD A--> FPGA: uart_link <--bytes--> command parser

This is a different route from the one in `docs/ADDING-INPUT-DESIGN.md` (sections 5 and 8),
where the FPGA itself acts as the USB device on AUX. With a real CH343 the chip does all
the USB work: its descriptors, its IDs and the driver binding are the chip's business,
not the FPGA's. AUX stays free.

## What the CH343 is (from WCH's own product page)

Source: WCH's CH343 product page, www.wch.cn/products/CH343.html (Chinese edition; the
English site could not be reached). Summarised, not quoted:

| Fact | From the page |
|---|---|
| USB side | Full-speed USB device, USB 2.0 compatible. Built-in firmware that acts as a standard serial port |
| Driver | Works with the CDC-class driver built into the operating system (no install), **or** WCH's own VCP driver (CH343SER), which adds more functions and higher rates |
| Baud rate | 50 bit/s to 6 Mbit/s, full duplex, separate built-in transmit and receive buffers |
| Format | 5 to 8 data bits; odd, even, mark, space or no parity |
| Handshake | RTS, DTR, DCD, RI, DSR, CTS; automatic RTS/CTS hardware flow control |
| UART supply | Own I/O supply pin: 5 V, 3.3 V, 2.5 V or 1.8 V |
| Clock | Built in, no crystal needed |
| IDs | CH343P has a built-in EEPROM; its VID, PID, max current and strings can be changed |
| Packages | SOP16, ESSOP10, QFN16 |

Not on that page, so not checked here: the default USB vendor/product ID (the design notes
give 1A86:55D3, WCH's), the exact descriptor layout, and the size of the internal buffers.
They are in WCH's datasheet CH343DS1.PDF, which was not downloaded.

What this means for Windows:

- With no WCH driver installed, Windows 10/11 bind their built-in CDC serial driver
  (usbser.sys) and a COM port appears. That is the "nothing to install" case.
- If WCH's CH343SER driver is installed, Windows uses that instead. The PC side still
  sees a COM port; the FPGA sees the same UART either way, because the driver only talks
  to the chip. So unlike the emulated route, the WCH driver's extra requests are not an
  FPGA problem.
- WCH also ships a signed CDC driver package (CH343CDC). It is not needed on Windows 10/11.

## Wiring (Cynthion r1.4, PMOD A)

PMOD A pins are 3.3 V LVCMOS (`IO_TYPE="LVCMOS33"` in Great Scott Gadgets' r1.4 board
file). Set the CH343 module's I/O supply to 3.3 V.

| PMOD A pin | FPGA ball | Signal | Direction |
|---|---|---|---|
| 1 | C9 | uart_tx | FPGA -> CH343 RXD |
| 2 | B9 | uart_rx | CH343 TXD -> FPGA (pull-up on) |
| 3 | D11 | uart_rts_n | FPGA -> CH343 CTS# (only with flow control) |
| 4 | C12 | uart_cts_n | CH343 RTS# -> FPGA (only with flow control, pull-up on) |
| 5 | - | GND | to the module's GND |
| 6 | - | 3.3 V | can feed the module's VIO |

Ball names come from the board file's PMOD A connector (`C9 B9 D11 C12 - - ...`). Pins 5
and 6 follow the usual Pmod layout; check the board's silkscreen before connecting.

The board's own UART to the debug controller (R14/T14) is not usable for this: the
debug controller sends it out over the CONTROL port, which the relay takes over.

## Gateware: `rtl/uart_link.v`

- 8N1, LSB first. Fractional baud divider in 1/256-clock steps: any rate from about
  916 bit/s to 7.5 Mbit/s at 60 MHz (at least 8 clocks per bit). 115200 is 520.83 clocks
  per bit with no drift; 4 Mbit/s is exactly 15.
- Receiver: two-flop input synchroniser, samples the middle of each bit, checks the start
  bit (ignores glitches) and the stop bit (framing errors and breaks are counted, the
  byte is dropped, and it waits for the line to go high again).
- Two 64-byte FIFOs (sizes are parameters), in LUT RAM.
- Byte streams for the command parser, valid/ready, same clock:
  `rx_data/rx_valid/rx_ready` (from the PC) and `tx_data/tx_valid/tx_ready` (to the PC).
- Flow control, when `cfg_flow` is 1: `uart_rts_n` goes high while fewer than 16 bytes
  are free, and a byte is sent only while `uart_cts_n` is low. Without it, a byte that
  finds the receive FIFO full is dropped and counted.
- Baud rate: 115200 after reset; `baud_set` + `baud_value` and `baud_reset` from the
  design; and the MAKCU baud-change frame `DE AD 05 00 A5 <rate, 4 bytes LE>` (for 4 Mbit/s:
  `DE AD 05 00 A5 00 09 3D 00`). The frame is recognised as it arrives, the new rate
  applies to the next byte, and the frame is taken out of the stream, so the command
  parser never sees it. Bytes that only start like the frame are passed on unchanged and
  in order. A rate outside the divider's range is refused and the old rate stays.
- Status outputs: current rate, change/refused pulses, overrun and framing-error pulses
  and 16-bit counters, FIFO levels.

## Host side: `host/ch343_link.py`

Standard library plus pyserial (already in the test environment). Lists COM ports (WCH
ones first), opens one at 8N1, sends the MAKCU baud frame and follows it to the new rate,
runs an echo test against the loop-back build, or sends a line and prints the reply.

    python host/ch343_link.py list
    python host/ch343_link.py echo --port COM5 --switch 4000000 --count 10000

## Tests

`python -m pytest sim/test_uart.py sim/test_uart_host.py -q` (about 3 s):

| Test | Checks |
|---|---|
| echo every byte value at 4 Mbit/s | all 256 values in and back out |
| default rate is 115200 without drift | every bit edge within 1 clock of ideal |
| receive with rate error | 115200 and 4 Mbit/s at +-3 %, 6 Mbit/s at +-2 % |
| MAKCU baud switch | frame at 115200, then text at 4 Mbit/s; frame removed; reply at 4 Mbit/s |
| MAKCU frame at other rates | 115200 -> 1M -> 2M in two steps |
| bytes that only look like a frame | partial frames, a stray DE before a frame, timeouts, plain text |
| refused rates | 10 Mbit/s, 0 and 500 bit/s refused, rate unchanged, frames still removed |
| baud set and reset from the design | 1 Mbit/s, then back to 115200 |
| overrun without flow control | 70 bytes into a full 64-byte FIFO: 6 dropped and counted, 64 intact |
| RTS flow control loses nothing | 200 bytes, parser stalled, CH343 reacting two bytes late: no loss |
| CTS holds the transmitter | nothing starts while CTS# is high; a byte in progress finishes |
| framing error and break | both counted, the next byte is received |
| glitch is not a start bit | a 3-clock low pulse is ignored |
| transmit back-pressure | 200 bytes through a 64-byte FIFO, back to back on the line |
| host helper (4 tests) | frame bytes match, echo, baud switch and CLI, over pyserial's loop:// |

The CH343 is modelled only as an ideal UART at the given rate. Not modelled: its real
buffer sizes, how quickly it reacts to CTS#, and its actual timing at 4 to 6 Mbit/s.

## Place and route

`python syn/build_uart.py --device 25k` (or `12k`, `--flow`) builds
`syn/cynthion_uart_check.v`: the relay unchanged plus the link on PMOD A, every received
byte looped back. Speed grade 6, seed 1, CABGA256, 0 nextpnr warnings, bit-stream made:

| Build | Board 60 MHz clock (link) | Relay 60 MHz | Relay 240 MHz | Logic cells | Flip-flops |
|---|---|---|---|---|---|
| 25k, no flow control | 114.6 MHz | 97.6 MHz | 304.6 MHz | 2,858 / 24,288 | 1,105 |
| 12k, no flow control | 114.6 MHz | 97.6 MHz | 304.6 MHz | 2,858 / 24,288 | 1,105 |
| 25k, RTS/CTS on | 115.5 MHz | 100.7 MHz | 308.9 MHz | 2,821 / 24,288 | 1,107 |

The link runs from the board's 60 MHz oscillator directly; it needs 60 MHz and reaches
about 115. The numbers include the relay in its current working-copy state.

## What is left

1. Connect the command parser (`rtl/km_cmd.v`, same `rx_*`/`tx_*` names) in place of the
   loop-back, in `cynthion_top`, and add the four PMOD pins to `syn/make_cynthion_lpf.py`.
2. Try it on a board with a real CH343 module: the echo test first at 115200, then
   `--switch 4000000`.
3. Check in the datasheet whether the CH343 needs anything on DTR/RTS before it sends,
   and how many bytes it still sends after CTS# goes high (the FIFO allows 16).
4. Read the default VID/PID and descriptor details from the datasheet if software has to
   find the port by ID.
