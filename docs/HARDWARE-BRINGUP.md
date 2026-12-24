# Running on a Cynthion r1.4 (LFE5U-25F)

The relay first ran on a board in December 2026. This file records what had to change to
get there, what has and has not been run, and how to load and look at a build.

Port use (see `rtl/cynthion_top.v`): CONTROL (USB-C) is the PC side, TARGET-A (USB-A) is
the device side, TARGET-C is not used. AUX is held in reset, or with `--usb-port` it is
the command port for the second PC (below).

The FPGA on the board this ran on is an LFE5U-25F-6BG256C: speed grade 6, read off the
chip. `syn/build.py` builds for grade 6 unless told otherwise.

## What has run

| | On the board |
|---|---|
| Device detected, unplug detected, device swapped while running | yes |
| Device enumerates on the PC through the relay | yes: a wired high-speed mouse and a wireless-mouse receiver (composite: mouse, keyboard, vendor) |
| High-speed negotiation with PC and device, first attempt | yes |
| High-speed reports relayed, no bad / repeated / lost packet counted | yes, over runs of about ten seconds of movement, at 500 to 8000 reports a second |
| The build with the control link and report stream (`--ctrl --stream`) relaying | yes |
| The USB command port (`--usb-port`): a serial port on the second PC with no driver to install | yes |
| Commands over it: `km.version`, `km.move`, `km.step`, `km.curve`, `km.play`; the report stream (`app0 status`, `app0 record`) | yes |
| Adding movement to a high-speed mouse, moving and lying still | yes: the cursor moves by exactly what was sent; a stored stroke came back report for report (docs/ADDING-INPUT-DESIGN.md section 9) |
| A mouse set to 8000, 4000, 2000, 1000 and 500 Hz passing through | yes, no bad packet |
| Timed steps sent a few milliseconds ahead from the second PC, about 2,100 a second for three seconds | yes: on time to 1.3 ms, every count delivered, every made report on the mouse's 125 us grid |
| Adding to a 1000 Hz mouse lying still (the rhythm memory of 2048 gaps in `hid_hold`) | yes: a hand's movement recorded as 5,862 reports and played back as added input came out as 5,862 reports, same counts, same order |
| Adding while the hand moves a 1000 Hz mouse | yes: every count inside the mouse's own reports, none made, 3,004 reports in 3,004 ms |
| A mouse set to 500, 1000, 2000, 4000 and 8000 Hz with movement added, lying still and moving | yes: every count delivered at each rate. Lying still, the reports made follow gaps that mouse makes; at 8000 Hz a text command for every report is more than the command port takes in, and steps share reports |
| A wireless receiver's endpoint for 64-byte status reports | yes: passed straight through, nothing sent again (it was held at first, and about one report in ten was sent again) |
| A mouse whose one endpoint carries movement and 64-byte reports | yes: 82 long reports, none damaged, none sent again |
| Five different report layouts read from the descriptor (with and without a report ID, 5 and 16 buttons, a wired and a wireless form of the same mouse) | yes |
| A full-speed mouse plugged straight in: passing through | yes: two mice, 1000 reports a second, no bad or repeated packet |
| A full-speed mouse: movement added, lying still | yes: seen from the PC, same counts in the same order |
| A full-speed mouse: movement added while the hand moves | **partly**: every count arrives, but about one report in twenty is sent again by the mouse (docs/ADDING-INPUT-DESIGN.md section 9, item 8) |
| A low-speed mouse | passes through; **adding does not work**: its descriptors were not read reliably |
| The command port under the CH343's USB ID (`--usb-id 1a86:55d3`), opened by WCH's own driver | yes: a program written for a MAKCU found the port, connected, read the buttons and moved the cursor, unchanged |
| Plain moves kept apart (the move queue): 3,000 `km.move` commands a millisecond apart | yes: 3,000 reports, each carrying one move as sent, in order |
| The build stored in the configuration flash and loaded from it at power-up | yes |
| The CH343 serial link, keyboard input, buttons, locks, the other commands | **no** |
| A hub, suspend and resume, long runs, a second board | **no** |

## What was wrong

Both problems are invisible to the simulation, which models neither the board's wiring nor
the pin delays.

1. **D+ and D- are crossed between each PHY and its connector.** The relay read every
   line state inverted and never saw a device. Fix: write USB3343 register 0x39 = 0x06
   (SwapDP/DM) on both PHYs at start-up (`relay_ctrl`, parameter `SWAP_DPDM`, set in
   `cynthion_top`). Great Scott Gadgets' own gateware writes the same value.
2. **The phase of the clock sent to the PHYs.** At the earlier default (6) the CONTROL
   PHY stopped answering after a few register writes; at 5 the TARGET PHY did too. 7, 0
   and 1 work with the full build; `cynthion_top` now uses 0. The table and what it does
   not settle are in docs/TECHNICAL.md section 10.

Things that looked like problems and were not: VBUS (TARGET-A is powered from CONTROL
through the board switch as intended), CC handling (CONTROL needs none from the FPGA), and
the hand-over of the CONTROL port from the debug controller.

## The USB command port

With `--usb-port` the AUX port is a full-speed USB serial port made in the FPGA
(`rtl/usbdev/`). The second PC sees a standard CDC serial port (USB id 1209:0001) and
needs no driver; the baud rate set on it means nothing. Commands and the report stream
run over it exactly as over the CH343 link (docs/CH343-LINK.md), so no serial module and
no PMOD wiring are needed.

Use a USB-A to USB-C cable into AUX. AUX has no pull-down on its CC pins without the
board's Type-C controller being programmed, which this build does not do, so a C-to-C
cable is not detected.

One program can have the port open at a time.

**Under a MAKCU's ID.** `--usb-id 1a86:55d3` gives the port the USB ID of the CH343 chip
a MAKCU uses, for software that finds its port by that ID. On a PC with WCH's driver
installed, Windows then uses that driver instead of the built-in one, and it sends the
chip's own vendor requests when the port is opened. Endpoint 0 answers them: a read
gets up to eight bytes (the chip version and type for request 0x5F, zeros otherwise) and
a write is acknowledged and ignored (`rtl/usbdev/usb_debug_ep0.sv`). With that the
driver starts the port and it is named as a CH343 port. The ID is WCH's: fine on your
own desk, not something to hand out. Through that driver a three-second run of timed
steps ended 1.2 to 1.6 ms off, against 1.3 ms with the built-in driver.

The port's receive buffer holds about a kilobyte and takes a packet whenever a whole one
still fits. With the 64-byte, one-packet-at-a-time buffer it started with, timed steps
sent ahead reached the FPGA more slowly than a dense run of them played: three seconds
of about 2,100 steps a second ended over 100 ms late. With the larger buffer the same
run ends 1.3 ms off, which is the link's fixed delay. (Measured with steps that only
wait, so nothing moves: send the run, then a command that is answered, and time the
answer. The answer comes when the last step begins, not when it ends.)

## Timing at speed grade 6

The full build with the command port fills 96% of the LUTs, and whether it meets 60 MHz
at grade 6 depends on the placement seed: of the seeds tried on one version of the design,
seven reached 55.5 to 57.7 MHz and two passed (61.0 and 61.2). Builds that missed by that
much ran on the board all the same, but only a passing one is known good. Sweep seeds
until one passes:

    python syn/build.py --cynthion --ctrl --stream --usb-port --seed N --tag try_N

The clock phase sent to the PHYs (below) was found by trial with particular placements;
a new placement has so far always worked at the default.

## Loading a build

    python syn/build.py --cynthion --ctrl --stream --usb-port --tag hw
    apollo configure build/hw/relay.bit

`apollo configure` loads the FPGA without writing the flash; a power cycle brings back
whatever is in the flash. It often fails on the first try ("Entity not found" or a
time-out); running `apollo info` and then trying again works.

Once the design runs it takes the CONTROL port from the debug controller, which then
disappears from the PC. To load again, press PROGRAM first: that gives the port back.
RESET restarts the FPGA from the flash, which drops a build loaded this way too.

Right after loading, move the mouse once before adding input: a made report is copied
from the mouse's last one, and there is none yet.

## Storing a build in the flash

A build in the configuration flash is loaded at power-up and by RESET, so the board
works as the relay with no PC to load it.

    python syn/store_flash.py write build/hw/relay.bit
    python syn/store_flash.py restart

Press PROGRAM first, as for loading. Before the first write, read out what the flash
holds and keep it: the board comes with Great Scott Gadgets' analyzer gateware there,
and writing that file back the same way restores it. `apollo flash-read` of more than
about 64 KB at a time returned nothing on the PC used here; read the megabyte in 64 KB
pieces.

`apollo flash-program` does the same write, but it sends a few thousand USB requests
with no retry. On the PC used here a request to the debug controller failed every few
hundred, each write stopped part-way, and the board was left with half a build in its
flash (it still loads over USB in that state, so nothing is lost but time).
`syn/store_flash.py` repeats a failed request, writes 4 KB at a time, reads each piece
back, and ends with a read of the whole file: 449 KB took eight repeated requests and
ended with nothing different.

## Looking inside without a logic analyser

    python syn/build.py --cynthion --debug-leds [--no-takeover] [--phase N] --tag dbg

The six FPGA LEDs, counted from the PMOD A end, are LED5 (red), LED4 (orange), LED3
(yellow), LED2 (green), LED1 (blue), LED0 (white).

| | USER released | USER held |
|---|---|---|
| `--debug-leds` | `relay_ctrl` state, binary, LED5 = bit 5 | since loading: LED5 a high-speed packet lost host to device, LED4 lost device to host, LED3 a bad packet seen, LED2 16 or more, LED1 a data packet repeated, LED0 16 or more |
| with `--no-takeover` | the same | LED5 TARGET D+ at the FPGA pin, LED4 D-, LED3 D+ as the PHY reports it, LED2 D-, LED1 TARGET PHY DIR, LED0 blinks |

`--no-takeover` leaves CONTROL with the debug controller, so the board can be loaded again
without pressing PROGRAM; the relay then has no PC to talk to, which is enough to look at
the device side.

States worth knowing (`rtl/relay_ctrl.v`): 8 waiting for a device, 16 full/low-speed
relay running, 39 high-speed relay running. A state that is a PHY command (2 to 7, 13, 22
and others) and does not change means that PHY has stopped answering: see the clock phase
above. Unplugging a device while the PC is talking to it counts as a lost packet.
