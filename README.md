# usb-relay-fpga

A transparent USB relay for a Lattice ECP5-25F with two ULPI PHYs:

    host (PC) <--USB--> PHY H <--ULPI--> FPGA <--ULPI--> PHY D <--USB--> device (mouse, hub, ...)

The host enumerates and uses the device through the FPGA. Every packet crosses in both
directions unchanged - tokens, data, ACK, NAK, STALL, NYET - at low, full and high speed.
The FPGA never answers for the device and never polls it.

On top of that, mouse and keyboard input can be added from a second computer: reports
are changed as they pass, and when the device has nothing to send the relay answers the
poll with a report of its own. That covers a high-speed device and a full- or low-speed
device behind a high-speed hub, and a full- or low-speed mouse plugged straight in
(movement, wheel, horizontal scroll and buttons; keyboards plugged straight in are not
covered). With nothing to add, every packet is still passed through unchanged. See
docs/ADDING-INPUT-DESIGN.md for what is and is not built.

Status: proven in simulation and in place-and-route. On a Cynthion r1.4 the relay has
run with high-speed mice from 500 to 8000 Hz, and movement has been added to 8000 Hz and
1000 Hz mice from a second PC over a USB command port, which can also carry a MAKCU's
USB ID for software written for one. Most of the rest has **not** run on
hardware: keyboards, buttons, hubs, full- and low-speed devices. The list is in
[docs/HARDWARE-BRINGUP.md](docs/HARDWARE-BRINGUP.md).

| Read | For |
|---|---|
| [docs/REPORT.md](docs/REPORT.md) | the short, plain-language report: what was built, what is proven, what is not |
| [docs/TECHNICAL.md](docs/TECHNICAL.md) | the full technical report |
| [docs/RESULTS.md](docs/RESULTS.md) | every test with its measured numbers |
| [docs/ADDING-INPUT-DESIGN.md](docs/ADDING-INPUT-DESIGN.md) | adding mouse and keyboard input: what is built, what is not, and what was measured against real mice on a board (section 9) |
| [docs/KM-COMMANDS.md](docs/KM-COMMANDS.md) | the command list (MAKCU / Medius style) |
| [docs/APPS.md](docs/APPS.md) | the two PC programs in `apps/` (Rust) |
| [docs/CH343-LINK.md](docs/CH343-LINK.md) | control link over a CH343 serial chip (built-in Windows driver): simulation and place-and-route only |

## Layout

| Path | What |
|---|---|
| `rtl/usb_relay_core.v` | the relay, technology independent (wires the four modules below together) |
| `rtl/fsls_repeater.v` | full/low-speed path: line-state repeater, 240 MHz |
| `rtl/fsls_add.v` | adding mouse input to a full/low-speed mouse plugged straight in, 60 MHz |
| `rtl/hs_channel.v` | high-speed path: byte cut-through between the PHYs, each byte passed on at the clock edge that samples it |
| `rtl/relay_ctrl.v` | port controller: attach, speed, reset, chirp, suspend, unplug |
| `rtl/ulpi_port.v` | ULPI link for one PHY |
| `rtl/usb_relay_top.v` | ECP5 wrapper: PLL, pins, reset |
| `rtl/cynthion_top.v` | the relay on a Cynthion r1.4: CONTROL to the PC, TARGET-A to the device |
| `rtl/uart_link.v` | UART link to a CH343 USB-to-serial module on PMOD A: byte streams for the command parser, FIFOs, RTS/CTS, MAKCU baud switch |
| `rtl/usb_parser.v`, `rtl/hid_desc.v` | read-only tap: finds the mouse and keyboard endpoints and their report layout from the descriptors as they pass |
| `rtl/hid_add_input.v` | adding input at high speed: changes reports as they pass, answers polls for an idle device |
| `rtl/km_cmd.v`, `rtl/curve_render.v` | command decoder (MAKCU text, Medius frames) and movement spread over time |
| `rtl/app_stream.v` | tells the PC program what passed and what was added (frames on the same serial port). Simulated; fits the board with the decoder (docs/APPS.md) |
| `rtl/ctrl_link.v` | joins the serial port, the decoder, the renderer and the stream; built in with `syn/build.py --cynthion --ctrl` (add `--stream` for the stream) |
| `apps/` | the two PC programs (Rust) |
| `host/ch343_link.py` | second-PC helper for the CH343 link (pyserial): list ports, baud switch, echo test |
| `syn/cynthion_uart_check.v`, `syn/build_uart.py` | place-and-route check: the relay plus the link on PMOD A, looped back |
| `syn/cynthion_r1_4.lpf` | Cynthion r1.4 pins (generated and checked by `syn/make_cynthion_lpf.py`) |
| `syn/relay.lpf` | constraints template - **pins to be filled in** |
| `syn/trial_pins.lpf` | stand-in pin-out used only for timing trials |
| `syn/build.py`, `syn/sweep.py` | synthesis, place-and-route, timing |
| `sim/` | simulation: PHY, wire, host, device and hub models, and the tests |
| `docs/` | reports and generated result tables |

## Running it

Tools: Python 3.12 and four pip packages (`pip install -r requirements.txt`): yosys and
nextpnr-ecp5 as YoWASP builds, zig as the C++ compiler, pytest. Nothing else is needed.
Developed and run on Windows; the scripts are written to work elsewhere but have only been
run there.

```
python -m pytest sim -q                 # every test except the long ones (about 15 minutes)
python -m pytest sim -q --slow          # everything, including 127 devices and real-world timing
python sim/results_table.py             # tables from the last test run
python syn/build.py --speed 6 --lpf syn/trial_pins.lpf     # synthesis, place-and-route, bitstream
python syn/sweep.py                     # several seeds and both speed grades
```

The tests compile the RTL into a cycle-accurate model (yosys CXXRTL) and drive it from
Python; no vendor simulator is used.

## Cynthion r1.4

What has and has not run on a board is in docs/HARDWARE-BRINGUP.md.

| Port | Use |
|---|---|
| CONTROL (USB-C) | to the PC (host side of the relay); also the port the FPGA is loaded through |
| TARGET-A (USB-A) | the USB device, e.g. a mouse; powered from the PC's VBUS on CONTROL |
| AUX (USB-C) | with `--usb-port`: the command port for the second PC, a USB serial port made in the FPGA (use a USB-A to USB-C cable). Otherwise its PHY is held in reset |
| TARGET-C | not used (it shares the TARGET PHY with TARGET-A) |

CONTROL is shared with the board's debug controller (Apollo). After `apollo configure`
the design takes the port over by toggling the FPGA_ADV pin, as Great Scott Gadgets'
own gateware does. To load a new design, press PROGRAM: Apollo takes the port back.

```
python syn/build.py --cynthion --device 25k     # board fitted with an LFE5U-25F
python syn/build.py --cynthion --device 12k     # board fitted with an LFE5U-12F
python syn/build.py --cynthion --device 25k --phase 5   # PHY clock 45 degrees earlier
apollo configure build/cynthion_25k_g6_p5/relay.bit    # load into the FPGA until power-off
```

The PHY clock phase is not settled without a board (`docs/TECHNICAL.md`, section 10):
try `--phase 5` first, then the default (6).

The two chips are the same die, but a bit-stream carries the chip's ID and is refused by
the other one, so build for the part that is actually fitted. The board's USB3343 PHYs
support 6-pin FS/LS serial mode (USB334x data sheet, section 6.6) and take their 60 MHz
clock from the FPGA.

| LED | Meaning |
|---|---|
| 0 | device attached |
| 1 | relay running |
| 2 | high speed |
| 3 | activity |
| 4 | design loaded |
| 5 | a high-speed packet was not passed on whole since power-up (dropped, or ended as an error). It stays on. Expected to stay off in normal use; unplugging a device in mid-packet can also set it |

## Building for another board

1. Fill in `syn/relay.lpf` (pins, I/O voltage). See `docs/REPORT.md` for the list of
   things that have to be known first.
2. Check the three parameters at the top of `rtl/usb_relay_top.v` (clock forwarding,
   PHY reset polarity, VBUS control bits).
3. `python syn/build.py --speed 6 --package <package> --lpf syn/relay.lpf`

The RTL is plain Verilog-2001. To use Lattice Diamond instead of the open-source flow, add
the five files in `rtl/` to a project with `usb_relay_top` as the top level and the same
`.lpf`.
