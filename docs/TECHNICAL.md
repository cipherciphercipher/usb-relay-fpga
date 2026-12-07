# USB relay in an ECP5-25F: technical report

Companion to `REPORT.md` (the short version). Complete result tables, generated from the
last test run, are in `RESULTS.md`.

Nothing here has been run on hardware. Every statement about behaviour is a statement
about the RTL in `rtl/` simulated against the models in `sim/`, or about place-and-route
of that RTL for the LFE5U-25F.

## 1. What was built

```
host (PC) <--USB--> PHY H <--ULPI--> FPGA <--ULPI--> PHY D <--USB--> device
          bus H                                        bus D
```

- PHY H faces the host; the relay looks like the device to it.
- PHY D faces the device; the relay looks like the host port to it.
- The relay passes every packet in both directions unchanged, at low (1.5 Mb/s), full
  (12 Mb/s) and high speed (480 Mb/s). It never generates, answers or alters a packet.

Assumptions about the hardware (to be confirmed, see section 10):

| Item | Assumed | Why |
|---|---|---|
| FPGA | LFE5U-25F die, speed grade 6 | given |
| PHYs | two ULPI PHYs, 60 MHz, with the optional 6-pin FS/LS serial mode (ULPI 1.1 section 3.10) | full/low speed cannot be relayed without it, see section 2 |
| ULPI clock | one 60 MHz clock common to both PHYs, driven by the FPGA (PHYs in clock-input mode) | lets both links share one clock domain |
| Reference clock | 60 MHz into the FPGA | PLL makes 60 MHz (logic), 60 MHz (PHYs, phase adjustable) and 240 MHz from it; any other frequency only changes PLL parameters |

## 2. Why there are two data paths

A host waits a limited time for the answer to a packet (USB 2.0 section 7.1.19):

| Speed | Host gives up after | Device may take |
|---|---|---|
| low / full | 16 to 18 bit times | 6.5 bit times (7.5 with a captive cable) |
| high | 736 to 816 bit times | 192 bit times |

A relay adds its delay twice (request down, answer up), so both directions together must
fit in what is left: 8.5 bit times at full/low speed, 544 at high speed.

In ULPI synchronous mode a PHY delivers a packet as bytes. The first byte (the PID) cannot
appear before the 8-bit SYNC and the 8-bit PID have been received, and the transmitting PHY
then sends its own SYNC before the PID. That is at least 18 bit times per direction at
full/low speed, more than the whole allowance. **A byte-level relay cannot work at full or
low speed**, whatever the FPGA does. At high speed the same structure costs about 150 bit
times per direction, which fits.

So:

| Speed | PHY mode | Relay works on | Module |
|---|---|---|---|
| low, full | ULPI 6-pin serial mode | the line state (D+, D-), like the repeater in a hub | `fsls_repeater.v` |
| high | ULPI synchronous mode | bytes, cut-through | `hs_channel.v` |

Both are plain logic. No processor, no UART, no packet buffering beyond a 32-byte
elasticity FIFO at high speed.

## 3. Modules

| File | Clock | Size | Function |
|---|---|---|---|
| `usb_relay_core.v` | - | wiring | two `ulpi_port`, `relay_ctrl`, `fsls_repeater`, two `hs_channel` |
| `ulpi_port.v` | 60 MHz | one per PHY | register writes, serial-mode entry/exit, RXCMD decode, packet receive and transmit, chirp, pin multiplexing |
| `relay_ctrl.v` | 60 MHz | one | port state machine (section 6) |
| `fsls_repeater.v` | 240 MHz | one | line conditioners, burst trackers, direction control (section 4) |
| `hs_channel.v` | 60 MHz | one per direction | PID check, cushion, FIFO, error forwarding (section 5) |
| `usb_relay_top.v` | - | ECP5 only | PLL, power-on reset, tri-state pins, clock forwarding, LEDs |

Whole design: 1,863 LUTs and 626 flip-flops, under 8 % of the 25F.

## 4. Full / low speed: `fsls_repeater.v`

In 6-pin serial mode the ULPI data pins become: `tx_enable`, `tx_dat`, `tx_se0` (to the PHY)
and `rx_dp`, `rx_dm`, `rx_rcv` (from the PHY). The repeater copies one PHY's receive pins
to the other PHY's transmit pins.

Per direction, in 240 MHz samples (4.17 ns):

```
pin -> 2 FF synchroniser -> SE0 filter (5 samples) + equal data delay -> output FF -> pin
```

- **Data** is taken from `rx_rcv`, the differential receiver, which switches cleanly once
  per bit. Delay in the FPGA: 10 samples, 41.7 ns.
- **SE0** is `rx_dp` and `rx_dm` both low. A differential crossover can look like SE0 for up
  to 14 ns (t_FST), so SE0 is only accepted after 5 consecutive samples (20.8 ns) and is
  then stretched by the same amount, which keeps its width and its alignment with the data.
- **Direction**: idle, host-to-device, device-to-host. A burst starts when a side leaves
  idle (K for four samples, or filtered SE0 from the host). The transmit enable is raised
  from the *undelayed* samples, so it is up before the delayed data reaches the output and
  the first bit of SYNC is not shortened. A burst ends one bit time after SE0 has returned
  to J (end of packet, end of reset, keep-alive, end of resume).
- **Not-a-packet limits**, always in low-speed bit times because a full-speed port behind a
  hub also carries low-speed packets after a PRE: J for 16 bit times without an end of
  packet (source vanished), device-side SE0 for 4 bit times (unplugged mid-packet), K for 8
  bit times (resume or remote wake-up; when the device lets go the relay releases at once
  and follows the host's resume instead).

Measured (section 9): 49.5 to 53.7 ns per direction from wire to wire, with 6 ns assumed for
each pass through a PHY; 4.16 ns of jitter (one sample); end-of-packet width error below one
sample. Because it works on line
states it is indifferent to packet type, address, length and to anything a hub or host
invents: bus reset, low-speed keep-alive, suspend, resume, remote wake-up and PRE all pass.

Timing closure at 240 MHz on a grade-6 part needed care: every decision is registered, the
state is one-hot, the one-bit timer is a shift register, the counters restart from zero by
synchronous reset and stop by clock enable. The first version reached 197 MHz; the final
figures are in section 9.

## 5. High speed: `hs_channel.v`

```
receiving ulpi_port              transmitting ulpi_port
PID byte      ------------------> TXCMD (0x40 | PID), 4 clocks later
data bytes    --> 32-byte FIFO --> one byte whenever the PHY raises NXT
FIFO empty    ------------------> STP (end of packet)
receive error ------------------> STP with 0xFF (PHY corrupts the packet on purpose)
```

- The PID's check nibble is verified; a packet without a valid PID is not forwarded (no
  receiver would have accepted it). Everything else, CRCs included, goes through as it
  came in. A packet with a bad CRC stays a packet with a bad CRC.
- **Cushion.** The transmitting PHY cannot be paused, so two clocks pass between the PID and
  the transmit request. Together with the PHY's own SYNC time this leaves several bytes
  waiting, which covers clock tolerance (+/-500 ppm each side, one byte over 1024) and the
  two PHYs inserting bit-stuffing pauses at different moments. The delay is the same for
  every packet, so inter-packet gaps are preserved (a start-split followed 88 bit times
  later by its token arrives the same way).
- **End of packet** is "the FIFO is empty when the PHY asks for the next byte". It does not
  depend on how quickly the receiving PHY reports the end.
- If the transmitting PHY is busy receiving when a packet should start, the packet is
  dropped after 32 clocks rather than sent late into another device's turn, and counted
  (`st_drop_*`). This did not happen in any test.

Measured one-way delay (start of packet to start of packet), in bit times:

| PHY pipeline (ULPI 1.1 allows receive 3 to 8 clocks, transmit start 1 to 2) | Delay per direction |
|---|---|
| fastest (3, 1) | 127 |
| middle (6, 2) | 159 |
| slowest (8, 2) | 175 |

Of this, 40 bit times are the SYNC and PID that must be received before anything can be
sent, 32 are the relay's own four clocks, the rest is PHY pipeline and ULPI handshaking.

## 6. Port controller: `relay_ctrl.v`

Function Control values used: `0x45` FS, `0x46` LS, `0x49` non-driving (disconnected),
`0x40` HS, `0x50` host port in reset (HS termination, chirp mode), `0x54` device chirp.
OTG Control: `0x00` on the host side, `0x66` on the device side (pull-downs, DrvVbus and
DrvVbusExternal; a board decision).

1. **Power-up.** Reset both PHYs. Host side non-driving (the host sees nothing). Device side
   host port, FS, serial mode.
2. **Attach.** D+ high = full speed, D- high = low speed, steady for 100 ms.
3. **Probe** (full-speed devices only). The host still sees nothing. The device port is put
   in reset for 12 ms and watched for a chirp K. This is the only signalling the relay
   originates: one bus reset, no packets. The chirp is not answered, so the device stays at
   full speed. It tells the relay whether it must chirp at the host later.
4. **Connect.** Host-side pull-up on D+ or D-, both PHYs to serial mode, repeater on.
5. **Host reset with a high-speed-capable device.** SE0 from the host for 3 us:
   - both PHYs back to synchronous mode, device port held in reset (`0x50`);
   - chirp K to the host for 1.05 ms (`0x54`, transmit without PID, data 0x00);
   - host answers K-J-K-J-K-J (each held 2.5 us) -> host side to `0x40`; when the device's
     own chirp K has ended, answer it with K-J-K-J... (42 us each) until the host goes
     quiet, then device side to `0x40`. Both links are high speed, `hs_channel` on;
   - no answer within 2.5 ms -> full-speed host: both PHYs back to FS serial mode and the
     repeater carries the rest of the reset.
   A device that chirped in the probe but not now would leave host and device at different
   speeds; the relay then drops off the bus and reconnects at full speed for good.
6. **High speed running.** 3 ms without a packet from the host means reset or suspend, as it
   does for a device: host side to FS terminations, wait 200 us, look. SE0 = reset (step 5).
   J = suspend: device side to FS as well, both PHYs to serial mode, repeater on. Resume
   (K, then high-speed idle) and remote wake-up go through the repeater; when K ends in SE0
   both PHYs go straight back to `0x40`.
7. **Unplug.** Full/low speed: device port at SE0 for 4 us while the relay is not driving it.
   High speed: the PHY's disconnect detector (RXCMD HostDisconnect during the SOFs the relay
   forwards). Either way the host-side PHY goes non-driving, so the host sees the unplug,
   and the controller returns to step 2.

Watchdogs: negotiation is abandoned after 100 ms; every line-state watcher is held cleared
outside the states that use it; a PHY command issued while the link is busy with a packet
or a chirp is held until the link is idle.

## 7. ULPI link, clocks, resets

- Register writes are immediate TXCMD writes, retried if the PHY raises DIR first.
- Serial entry: write Interface Control `0x09` (6-pin serial, ClockSuspendM). DATA[2:0] are
  held low from that moment so `tx_enable` never floats; the pins switch to the serial
  signals after DIR has been high for four clocks, or after 64 clocks if a PHY keeps DIR
  low. Exit: STP high until DIR drops.
- `oe = ~DIR` is combinational, as usual for ULPI. In serial mode DATA[2:0] are driven and
  DATA[7:3] are never driven.
- Clock domains: 60 MHz (everything ULPI) and 240 MHz (line resampling). The only signals
  that cross are three quasi-static levels, each through two flip-flops. The USB receive
  pins are asynchronous to both and are synchronised where they are sampled.
- The top level holds reset until the PLL has been locked for 32,768 cycles.

## 8. Verification

### 8.1 Bench

The RTL (`usb_relay_core` in a pin-packing wrapper) is compiled by yosys into a
cycle-accurate C++ model (CXXRTL) and stepped from Python once per 240 MHz edge. Around it,
event-driven with 1 ps resolution:

| Model | File | Level |
|---|---|---|
| USB wire pair | `usbline.py` | D+/D- with drivers, pull-ups, pull-downs, RC rise/fall, a log of every change, detection of two drivers fighting. High speed: terminations, chirp level, packets as timed byte strings |
| ULPI PHY | `ulpi_phy.py` | written from the ULPI 1.1 specification: DIR/NXT/STP, turnaround, NXT throttling, RXCMD, aborted writes, serial mode entry/exit, pull-up / termination control from the registers, HS receive and transmit with pipeline delays and a one-byte holding register, chirp, HostDisconnect. Records every protocol violation by the link |
| Host | `usbhost.py` | debounce, reset, HS chirp handshake, SOF / keep-alive / micro-SOF, SETUP/IN/OUT/PING, retries, **time-out at 16 (FS/LS) or 736 (HS) bit times** |
| Device | `usbdev.py`, `usbdevice.py` | real descriptors (mouse, composite of three HID interfaces), control endpoint, interrupt endpoints, own clock, programmable response delay, device-side HS handshake, suspend/resume, 16 / 736 bit-time wait for the host's ACK |
| Hub tree | `usbhub.py` | hub function (descriptor, port power/reset/status, status-change endpoint), tree of devices, PRE handling on a full-speed root, transaction translator on a high-speed root; host-side hub driver |

Full and low speed are simulated bit by bit: separate bit clocks for host and device
(+/-500 ppm, +/-2500 ppm, +/-1.5 %), per-edge jitter, D+/D- skew that produces false
SE0/SE1 at crossovers, and a differential receiver that outputs rubbish during SE0.
High speed is simulated at byte level on the wire and cycle-accurately on ULPI.

Checks made by every relay test:
- the host read exactly the descriptors the device holds, and received exactly the reports
  that were queued;
- every packet on one bus appears byte for byte on the other (bit-level taps at FS/LS,
  packet logs at HS);
- no two drivers ever fought on a wire, no ULPI pin was driven by both sides, the PHY model
  logged no protocol violation;
- no host time-out, no CRC error, no packet dropped by the relay.

### 8.2 Limits of the simulation

- The PHY model is written from the ULPI specification; it is not a vendor model. A PHY that
  deviates (serial mode missing, different DIR behaviour, longer pipeline) is not covered.
- Analogue behaviour is represented only as delays, RC rise times and glitches.
- The hub and the devices behind it are one behavioural model of the hub's upstream port.
  Its packets, timing and split/PRE behaviour follow USB 2.0 chapter 11, but no real hub's
  quirks are in it.
- Simulated metastability does not exist; the synchronisers are there by construction.

Two assumptions that the RTL and the PHY model share (so no test could catch them being
wrong) were checked against published data sheets on 2026-11-29:

| Assumption | Checked against | Result |
|---|---|---|
| 6-pin serial pin map: DATA0 tx_enable, DATA1 tx_dat, DATA2 tx_se0 (into the PHY); DATA3 int, DATA4 rx_dp, DATA5 rx_dm, DATA6 rx_rcv (out of the PHY) | TI TUSB1210 data sheet, "Modes vs ULPI Pin Status" table | matches |
| High-speed pipeline delays: receive 3 to 8 clocks, transmit start 1 to 2 | TI TUSB1310A data sheet, ULPI timing table | matches |

Not re-checked against the text of the ULPI 1.1 specification:
whether DIR is high during serial mode (both cases are handled and tested), and that serial
mode is left by asserting STP.

### 8.3 Bugs the bench found in the RTL

| Bug | Symptom | Found by |
|---|---|---|
| a duration flag was one cycle stale at a symbol change | end-of-packet J hold skipped; relay then drove SE0 against the device for 29 ns | wire contention check, first FS run |
| chirp detector not cleared between devices | a full-speed mouse plugged in after a low-speed one was taken for high-speed capable | unplug/replug test |
| HS receive error only acted on at end of packet | a corrupted packet was forwarded looking valid | corrupted-packet test |
| 240 MHz logic too deep | 197 MHz at grade 6 | place-and-route |
| a PHY command given while a packet was going out would have been lost, hanging the controller | none seen in simulation | reading the code |
| "port empty" was judged from the first sample after a pin-mode change | would have undone the full-speed fallback of section 6 step 5 | reading the code; now covered by the stops-chirping test |

All fixed; the tests that found them are part of the suite.

## 9. Results

82 tests, all passing on the final RTL, about 52,000 packets compared between the two
sides of the relay. Six of them are measurements (hub depth, and the 127-device tree at the
legal worst case) whose recorded answer is
"does not fit" (below). See `RESULTS.md` for every test. Summary of the measurements:

| Quantity | Low speed | Full speed | High speed |
|---|---|---|---|
| Relay delay, one direction | 50 to 54 ns = 0.08 bit | 50 to 54 ns = 0.64 bit | 127 / 159 / 175 bit times with the fastest / middle / slowest PHY (265 / 331 / 365 ns) |
| Added to the turn-around (both directions) | 0.16 bit | 1.24 bit | 247 / 311 / 343 bit times |
| Turn-around at host, device at its slowest | 7.66 bits (7.5 + 0.16) | 8.74 bits (7.5 + 1.24) | 439 / 503 / 535 bits (192 + relay) |
| Host limit | 16 | 16 | 736 |
| Margin left | 8.3 bits | 7.3 bits | 297 / 233 / 201 bits |
| Sampling jitter added | 4.2 ns of a 667 ns bit | 4.2 ns of an 83 ns bit | none (re-timed by the PHY) |

### Hub depth

A chain of hubs behind the relay, each with the largest hub and cable delay USB allows, the
device answering as late as allowed, the host as impatient as allowed:

| Root link | Hubs USB allows | Hubs that still fit behind the relay | Measured at that depth | First depth that fails |
|---|---|---|---|---|
| full speed | 5 | 4 | 14.46 of 16 bit times | 5: host times out; needs about 16.1 (1.68 more per hub) |
| high speed | 5 | 2 | 704 of 736 bit times | 3: host times out; needs about 804 (100 more per hub) |

This is arithmetic, not a defect that tuning removes: at high speed the relay costs about
as much of the time-out as three worst-case hubs. With devices that answer faster than the
192-bit limit (most do, by a wide margin) deeper trees work; they are just not guaranteed.

### All 127 addresses at the legal worst case

The 127-device tree (root hub, 7 hubs, 10 more hubs, 109 devices; deepest devices three
hubs from the relay) was also run with every hub and cable at its largest allowed delay
and every device answering as late as allowed. The host driver disables the port of a
device it cannot enumerate and carries on, as a real host does.

| Case | Root link | PHY | Working | Worst turn-around of those |
|---|---|---|---|---|
| normal timing | full speed | middle | 127 of 127 | 6.1 of 16 |
| normal timing | high speed | middle | 127 of 127 | 574 of 736 |
| worst case, 3 hub layers | full speed | middle | 127 of 127 | 12.8 of 16 |
| worst case, 3 hub layers | high speed | middle | 113 of 127 | 705 of 736 |
| worst case, 2 hub layers (seven 17-port hubs) | high speed | middle | 127 of 127 | 707 of 736 |
| worst-case hubs, 3 layers, device answers in 100 bit times | high speed | middle | 127 of 127 | 718 of 736 |
| worst case, 3 hub layers | high speed | fastest | 113 of 127 | 646 of 736 |
| worst case, 3 hub layers, `HS_CUSHION = 1` | high speed | fastest | 127 of 127 | 728 of 736 |

The 14 lost devices are exactly the high-speed devices three hubs deep. (Full- and
low-speed devices at that depth are served by the transaction translator of the hub above
them, which is only two hubs deep, so they are not affected.)

The budget for that position is 736 - 192 (device) - 300 (three hubs, both ways) = 244 bit
times for the relay, both directions together. Measured relay share: 247 / 311 / 343 with
the fastest / middle / slowest PHY, of which the FPGA's own four clocks per direction are
64. With middle-of-the-range PHYs the PHYs and the unavoidable wait for SYNC and PID
already take 247, so no FPGA change can make this case fit. With the fastest PHYs it is 3
bit times over, and `HS_CUSHION = 1` (one clock less wait per direction, 16 bit times per
round trip) brings it inside. `HS_CUSHION` is a parameter of the top level; the default
stays 2 because the extra clock is margin against a receive hiccup in the first two bytes
of a packet, and it only decides a pass or fail in this one corner.

### Place-and-route

Open-source flow (yosys 0.71, nextpnr-ecp5 0.11), LFE5U-25F, CABGA256, stand-in pin-out
(host PHY on the left edge of the die, device PHY on the right).

| Speed grade | Runs | 60 MHz ULPI clock | 240 MHz sampling clock |
|---|---|---|---|
| 6 | 4 seeds | 96.5 to 103.9 MHz (+61 % to +73 %) | 280.6 to 317.1 MHz (+17 % to +32 %) |
| 8 | 1 seed | 128.1 MHz | 415.5 MHz |

Every run meets timing. A bit-stream is produced by `syn/build.py` (`ecppack`).

### ULPI pin timing (not closed; needs the board)

The clock-to-clock figures above say nothing about the pins. nextpnr reports the pin
delays of the trial fit but cannot constrain them:

| Path in the FPGA (trial pin-out, grade 6) | Delay |
|---|---|
| ULPI input pin to a 60 MHz register (DIR, NXT, DATA) | 8.5 to 9.2 ns |
| 60 MHz register to a ULPI output pin (DATA, STP) | 6.5 to 7.0 ns |
| DIR pin to DATA output enable (combinational) | 8.9 to 9.5 ns |
| serial-mode receive pin to the first 240 MHz register | 5.0 ns |
| 240 MHz register to a serial-mode transmit pin | 5.8 to 6.4 ns |

ULPI needs NXT and DIR to act on the link within the same 16.7 ns cycle, so they cannot
simply be registered at the pin. With the PHY clock leaving the FPGA in phase with the
internal clock the input side does not close on paper:

```
clock out of FPGA 3.5 + PHY output delay 6 (assumed) + board 0.5 + input path 9.2 = 19.2 ns  > 16.7
```

So the PHY clock comes from its own PLL output (`ULPI_CLK_PHASE` in `usb_relay_top.v`,
45 degree steps). The default makes the PHY clock a quarter period (4.17 ns) early:

| | In phase | Quarter period early (default) |
|---|---|---|
| PHY output reaches FPGA register, slack | -2.5 ns | +1.6 ns |
| FPGA output reaches PHY, slack (PHY set-up 5 ns assumed) | +7.7 ns | +3.5 ns |

The PHY figures in this sum (6 ns output delay, 5 ns set-up) are assumptions, the FPGA
figures come from a stand-in pin-out, and the paths were not optimised by the placer
because the open-source flow has no pin-timing constraints. The sum has to be redone with
the real pins and the PHY data sheet, and the phase chosen from it; Lattice Diamond can
constrain these paths properly (`INPUT_SETUP`, `CLOCK_TO_OUT`).

## 10. What has to be known before a board build

Answered for the Cynthion r1.4 (`rtl/cynthion_top.v`, `syn/cynthion_r1_4.lpf`): the PHYs
are USB3343, which implement 6-pin FS/LS serial mode and assert DIR in it (USB334x data
sheet, section 6.6, table 6.9; Interface Control bit 0 and ClockSuspendM as used here); the
FPGA drives one 60 MHz clock to both PHYs from the board's 60 MHz oscillator; all pins are
3.3 V; PHY reset is active low; the PC side is the CONTROL PHY, which the board's debug
controller hands over only while the FPGA toggles FPGA_ADV (T6) with a 20 ms period, as
GSG's ApolloAdvertiser does, and takes back on PROGRAM; the AUX PHY is held in reset;
VBUS for TARGET-A is the CONTROL port's VBUS through a board switch; the FPGA is an LFE5U-12F (25F is a listed substitute). Built for both parts at
speed grade 6: ULPI clock 97 MHz (needs 60), sampler 291 MHz (needs 240), 1,831 LUTs.
USB3343 timing in ULPI clock-input mode (data sheet table 4.4): set-up 3 ns, hold 0 ns,
output delay 0.5 to 6.0 ns. With the real pins nextpnr reports at most 11.4 ns from a ULPI
input pin to a 60 MHz register and 9.8 ns from a register to an output pin. Repeating the
section 9 sum with these figures (clock out of the FPGA still taken as 3.5 ns, board 0.5 ns):

| PHY clock | Input side slack | Output side slack |
|---|---|---|
| quarter period early (`ULPI_CLK_PHASE` 6, default) | about -0.6 ns | about +2.7 ns |
| 3/8 period early (`ULPI_CLK_PHASE` 5) | about +1.5 ns | about +0.6 ns |

These are estimates (the clock-out delay is not measured and the worst pin path is used for
every pin), so both are built: `python syn/build.py --cynthion --device 25k --phase 5`. Try
phase 5 first on the board, then 6. Still open: a first run on hardware.

For any other board:

1. PHY part number. Does it implement ULPI 6-pin FS/LS serial mode (Interface Control bit
   0)? Does DIR go high in serial mode? Both behaviours are handled, but without serial
   mode full/low speed cannot work on this hardware at all.
2. Who drives the 60 MHz ULPI clock, and is it the same clock for both PHYs? If each PHY
   makes its own clock, the two links are asynchronous and the high-speed path needs a
   clock-domain crossing that is not in this design.
3. Reference clock frequency and pin.
4. All ULPI pins (2 x 12) and their I/O voltage. PHY reset pin and its polarity.
5. How VBUS reaches the device port: PHY charge pump / CPEN pin (DrvVbus,
   DrvVbusExternal), an FPGA pin, or always on. `D_OTG_CTRL` in the top level sets the PHY
   bits.
6. FPGA package, and whether the part is marked 25F or 12F (same die, different ID in the
   bit-stream).
7. Optional: LED pins.

## 11. Known limits and deliberate choices

- One bus reset is originated by the relay at plug-in (the probe, section 6). No packet is
  ever originated.
- At high speed the relay needs about 3.6 ms of the host's reset for the chirp exchange.
  USB resets last at least 10 ms, so this is inside the specification, but a host that
  resets for less than about 4 ms would lose its first packets.
- A high-speed-capable device on a full-speed-only host makes the relay try the chirp at
  every reset (1 ms K that the host ignores) before carrying on at full speed.
- High-speed packets without a valid PID are not forwarded. Packets with errors detected by
  the PHY are forwarded as errors.
- Hub depth behind the relay: see section 9.
- Low-power PHY modes are not used; both PHYs stay awake during suspend.
- Test modes (Test_J, Test_K, Test_Packet) are not handled specially.

## 12. Reproducing

```
python -m pytest sim -q --slow          # all tests; writes build/results.jsonl
python sim/results_table.py > docs/RESULTS.md
python syn/sweep.py                     # place-and-route: 4 seeds at grade 6, 1 at grade 8
python syn/build.py --speed 6 --lpf syn/trial_pins.lpf     # one run with a bit-stream
```
