# USB relay in an FPGA: what was built and what is proven

This is the short, plain-language report. The full detail is in
[TECHNICAL.md](TECHNICAL.md), and every test with its numbers is in
[RESULTS.md](RESULTS.md).

**Read this first:** almost everything here is from simulation. "Works" below means two
things only: it works in a detailed simulation, and it fits the real chip with timing to
spare. The one exception is the relay itself, which has now passed a high-speed mouse to a
PC on a Cynthion r1.4; adding input has not been run on a board. What ran, what did not
and what had to change is in [HARDWARE-BRINGUP.md](HARDWARE-BRINGUP.md). Section 7 lists
what only a board can tell.

## 1. What it is

A design for the Lattice ECP5-25F that sits between a PC and a USB device, with one USB PHY
chip on each side. The PC sees the device, sets it up and uses it, through the FPGA.

It is a **full relay**: every packet crosses unchanged in both directions, including ACK,
NAK, STALL and (at High Speed) NYET. The FPGA never answers the PC on the device's behalf
and never polls the device on its own. (The one exception is the adding-input path at High Speed, when there is input to add: see ADDING-INPUT-DESIGN.md.)

## 2. Result at a glance

| Goal | Result |
|---|---|
| Relay for ECP5-25F with two USB PHYs | Done. Plain Verilog, 5 files plus a chip wrapper, under 8 % of the chip |
| Mouse to host, relay in the middle, simulated fully | Done at Low, Full and High Speed |
| Pass ACK and NAK, full relay | Done. Checked packet by packet: both sides of the relay always carry the same bytes |
| Reply back in time, with the real time-out enforced | Done. Numbers in section 4 |
| Hubs, composite devices, LS/FS/HS mix, 127 devices, plug/unplug | Done, with one honest limit on hub depth (section 6) |
| Fits the chip at speed grade 6, with margin | Done. Section 5 |
| Pin constraints | Left open on purpose: there is no board yet. Template is ready (section 8) |

## 3. Before and after

Compared with an earlier attempt that put a soft processor and a serial link in the data
path:

| | Earlier attempt (soft CPU + UART) | This design |
|---|---|---|
| What sits in the data path | a processor and a serial link | logic only |
| Delay added | about 1.8 ms | 0.05 microseconds at Low/Full Speed, about 0.28 microseconds at High Speed |
| Who answers the PC | the FPGA, from stored data | the device itself, every time |
| 60 MHz at speed grade 6 | missed | met: reaches 96 to 100 MHz |
| Speeds | - | Low, Full and High |

## 4. Does the reply get back in time?

A PC only waits so long for an answer. The relay delays the question on the way down and
the answer on the way back, so it uses up part of that wait. A "bit time" is how long one
bit takes on the wire.

| Speed | PC gives up after | Device may use | Relay uses (both ways) | Worst case measured | Spare |
|---|---|---|---|---|---|
| Low (1.5 Mb/s) | 16 bit times | 7.5 | 0.16 | 7.66 | 8.3 bit times |
| Full (12 Mb/s) | 16 bit times | 7.5 | 1.24 | 8.74 | 7.3 bit times |
| High (480 Mb/s) | 736 bit times | 192 | 199 to 295 | 391 to 487 | 249 to 345 bit times |

- The simulated PC uses the shortest wait the USB standard allows (16 and 736). A real PC
  may wait a little longer, never less.
- The High Speed range comes from the PHY chips: the standard lets them take between 3 and
  8 clock ticks to hand a byte over. The table shows the fastest and the slowest allowed.
- A broken device that answers too late still fails, exactly as it does without the relay.
  The relay does not cover for it.

Why Low/Full Speed is done differently from High Speed: at those speeds a PHY chip takes
longer to hand over one byte than the PC is willing to wait in total. So there the FPGA
copies the raw line signal instead (sampled 240 million times a second), the way a USB hub
does. At High Speed there is time, and it copies bytes. Each byte is passed on at the same
clock tick it arrives on; nothing is held back. Of the delay in the table, the FPGA itself
is one clock tick each way (16 bit times in total). The rest is the two PHY chips.

## 5. Does it fit the real chip?

Placed and routed for the ECP5-25F with the open-source tools (yosys, nextpnr), four
different runs at speed grade 6 and one at grade 8.

| Clock | Needed | Reached at grade 6 (worst to best of 4 runs) | Reached at grade 8 |
|---|---|---|---|
| PHY clock | 60 MHz | 96 to 100 MHz (+60 % to +67 %) | 135 MHz |
| Line sampling clock | 240 MHz | 265 to 301 MHz (+10 % to +25 %) | 423 MHz |

Size: 1,908 of 24,288 logic cells (under 8 %). A bitstream was produced.

These runs used a made-up pin layout, because the real one is not known yet. That is good
enough for the logic. It says nothing yet about signal timing at the pins.

## 6. What was tested

85 tests were run on the final design. 85 passed, 0 failed. Five of them are measurements
whose answer is "does not all fit" (hub depth and the hardest 127-device runs, see below).
Between them the tests compared about 52,000 packets on the two sides of the relay.

| Group | What it covers | Result |
|---|---|---|
| Mouse through the relay | plug in, PC reads all descriptors, mouse reports arrive; compared byte for byte with the mouse's own data; Low, Full, High | pass |
| Same session with and without relay | the packet stream is identical | pass |
| NAK, STALL, NYET, PING | the PC sees every one the device sends, same count on both sides | pass |
| Slow device | device answers at the last allowed moment | pass |
| Too-slow (broken) device | PC times out the same with and without relay | pass |
| Unplug and replug | PC sees the unplug after 5 millionths of a second (Low/Full) or 0.3 ms (High); same mouse again; mouse of another speed | pass |
| Clock mismatch, jitter, skew | PC and device clocks at opposite ends of tolerance, noisy edges | pass |
| Awkward PHY chips | PHY that stalls, interrupts register writes, or signals differently | pass |
| Bus reset, sleep, wake | reset forwarded with the same width; PC sleep and resume; device wakes the PC | pass |
| Every packet type and size | all packet kinds, up to 1023 / 1024 bytes, worst-case bit patterns, tightest gaps | pass |
| Line noise | glitches are not turned into traffic; rubbish does not wedge it | pass |
| Corrupted packet | comes out corrupted too, not repaired, not hidden | pass |
| PHY that stalls in the middle of a High Speed packet (two set cases, then 60 at random) | short pauses are absorbed; otherwise the packet is not passed off as good: it is ended as an error or counted as cut short, a fault light comes on, and the next packet is intact | pass |
| High Speed device on a Full Speed PC, and the reverse | falls back to Full Speed cleanly | pass |
| Misbehaving High Speed device | one that stops doing the High Speed handshake: relay reconnects it at Full Speed | pass |
| Hub with one of everything | LS, FS and HS mice, composite device (3 interfaces), two more hubs, 12 devices | pass on a Full Speed link and a High Speed link |
| Plug/unplug behind a hub | device out, different device in, whole hub out and back, whole tree out and back | pass |
| 127 devices | every address used: 18 hubs in 3 layers, 109 devices | pass on both links |
| Real-world timings | nothing shortened: 100 ms plug-in debounce, 20 to 50 ms resets | pass |

### All 127 devices, including at the slowest timing the standard allows

The 127-device test passes: 127 of 127 on both links. It was then made harder: every hub,
cable and device as slow as the standard permits, the PC as impatient as it permits.

| Setup | Full Speed link | High Speed link |
|---|---|---|
| Normal timing, 3 layers of hubs | 127 of 127 | 127 of 127 |
| Everything at its slowest, 3 layers of hubs | 127 of 127 | **113 of 127** |
| Everything at its slowest, 2 layers of hubs | not run | 127 of 127 |
| Slowest hubs, 3 layers, devices answering in 100 bit times instead of 192 | not run | 127 of 127 |
| Everything at its slowest, 3 layers of hubs, fastest PHY chips | not run | 127 of 127 |

The 14 that drop out are the High Speed devices sitting three hubs away from the relay.
The PC gives up on each of them and carries on with the other 113; nothing else is
disturbed. This cannot be fixed in the FPGA: with middle-of-the-range PHY chips, the two
PHYs alone use up the time that is left, before the FPGA adds anything. It only bites if
all of these are true at once: High Speed, three hubs deep, the slowest hubs and cables
allowed, and a device that waits the full 192 bit times before answering.

### What does not pass

| Case | Result | Why |
|---|---|---|
| 5 hubs in a row behind the relay, Full Speed, everything at its legal worst | does not fit: the PC times out. It would need about 16.1 bit times, the limit is 16 | USB allows 5 hubs. The relay costs about as much as one. 4 fit (14.5 of 16) |
| 3, 4 or 5 hubs in a row behind the relay, High Speed, everything at its legal worst | does not fit: the PC times out. 3 hubs would need about 756 bit times, the limit is 736. In the 127-device tree this loses 14 devices | at High Speed the relay costs about as much as two and a half worst-case hubs. 2 fit (656 of 736) |

"Legal worst" means the slowest hubs, longest cables and slowest device the standard
permits, against the least patient PC it permits. Real parts are usually far quicker, so
deeper chains will often work. They are just not guaranteed. A device plugged straight into
the relay, or through one or two hubs, is inside the guarantee.

The simulated hub is a model of a hub written from the USB standard, not a copy of any
real hub chip.

## 7. What cannot be known without a board

| Unknown | Why it matters |
|---|---|
| Whether the PHY chips have "serial mode" | Low and Full Speed depend on it. Without it only High Speed could work |
| Exact behaviour of the real PHY chips | the simulated PHY is built from the ULPI standard, not from the chip maker's model |
| Signal timing at the pins | needs the real pin layout and the PHY data sheet. On paper it is tight (the PHY's signals take 10 to 12 ns to get through the FPGA's input logic; passing High Speed bytes on in the same clock added 2 to 3 ns of that), so the PHY clock has an adjustable phase to trade this off. To be settled on the real pin-out |
| Signal quality on the wires | the relay adds 4 ns of edge wobble at Full Speed; fine on paper, unmeasured |
| How fast the real PHYs hand bytes over | sets the High Speed spare time (section 4) |
| Whether the real PHYs keep bytes flowing at High Speed the way the simulated one does | the relay holds nothing back, so it relies on this. If it goes wrong a fault light shows it, and one build setting (`HS_WAIT`) puts a wait back in |
| Power to the device (VBUS) | how the board switches 5 V to the device port |
| Behaviour with real PCs and real devices | simulation follows the standard; real products sometimes do not |

## 8. What is needed before a board build

1. The PHY part number.
2. Who makes the 60 MHz PHY clock (FPGA or PHY), and that both PHYs share it.
3. The FPGA's own clock: which pin, what frequency.
4. Pins for both PHYs (12 each: 8 data, DIR, NXT, STP, clock), the PHY reset pin and whether
   it is active low, and the I/O voltage (3.3 V or 1.8 V).
5. How the device port gets its 5 V.
6. The FPGA package, and whether the chip is marked 25F or 12F.
7. LED pins, if wanted.

`syn/relay.lpf` is the constraints file with every line ready and the pin names left blank.

## 9. Assumptions made

| Open point | Assumed |
|---|---|
| Which PHY chips | standard ULPI PHYs at 60 MHz that support 6-pin serial mode |
| Who drives the PHY clock | the FPGA, one clock for both PHYs |
| Tools | open-source ECP5 flow (yosys, nextpnr). The design is ordinary Verilog and opens in Lattice Diamond unchanged |
| High Speed | included, because hubs with split transactions need it |

## 10. Where things are

| Path | What |
|---|---|
| `docs/REPORT.md` | this report |
| `docs/TECHNICAL.md` | the full technical report |
| `docs/RESULTS.md` | every test with its numbers |
| `rtl/` | the design |
| `sim/` | the simulation and tests |
| `syn/` | build scripts and constraints |

To re-run everything: `python -m pytest sim -q --slow`, then `python syn/sweep.py`.
