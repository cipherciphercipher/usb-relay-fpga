# PC apps: app0 and app1 (Rust)

Two command-line programs in `apps/`, a Cargo workspace with no external crates.

**Status.** app0's `status` and `record` have run against a board over the USB command
port (docs/HARDWARE-BRINGUP.md); nothing else here has. Both programs build and
are tested against a stand-in for the FPGA (`sim/app_bridge.py`, plain Python). The
FPGA side of the app0 lane is `rtl/app_stream.v`; it is tested in simulation
(`sim/test_app_stream.py`), and in one of those tests the real app0 records from
frames the simulated FPGA produced. The two have not run against each other live: the
simulation is far slower than real time, so the frames are captured first and then
served to app0. app1 speaks the text commands of `rtl/km_cmd.v`, which is tested
separately (`sim/test_km.py`).

## The two programs

| Program | What it is for | Lane |
|---|---|---|
| `app0` | keeps its view of the FPGA in sync, receives the parsed reports, records them, learns a movement model from real movement | binary frames (below) |
| `app1` | sends commands, plays strokes made from the model, checks what was added against what was recorded | km.* text ([KM-COMMANDS.md](KM-COMMANDS.md)) |

Over one serial port only one program can open the port, so frames and km.* text may
share a stream: 0xA5 never appears in km.* text, and `frame::Demux` tells them apart
byte by byte. The FPGA has one serial port and does the same (`rtl/ctrl_link.v`): an
A5 between commands that is followed by 5A starts a frame; followed by anything else it
is a Medius frame and goes to the command decoder. A frame to the PC is sent whole,
between two bytes of command replies.

## Commands

```
app0 [--link L] status                    sync and print the FPGA's state
app0 [--link L] config                    print the settings
app0 [--link L] set KEY VALUE             change one (stream, add_input, max_step, slot)
app0 [--link L] monitor                   live decoded reports
app0 [--link L] record FILE --secs N      reports to CSV
app0 train REC.csv MODEL                  learn a movement model from a recording

app1 [--link L] version
app1 [--link L] move X Y [--ms N]         one move, or spread over N ms
app1 [--link L] click BTN | button BTN 0|1
app1 [--link L] curve X Y --model M [--log F]          one stroke to (X, Y)
app1 [--link L] run --model M --count N --seed S --log F   N strokes with pauses
app1 check REC.csv --log SENT.csv         delivery and likeness
```

`L` is `tcp:HOST:PORT` (default: the stand-in, ports 7650 and 7651) or `COMn` for a
serial port. On a serial port the program asks the FPGA for 4 Mbaud when it connects
and puts 115200 back when it ends. `COMn@baud` asks for another rate; `COMn@115200`
leaves the rate alone.

## Layout

```
apps/relaylink/src/   shared library
  frame.rs    frame types, encode, crc8, Demux
  link.rs     Link trait; TCP and Windows serial port
  km.rs       km.* command builders (every name checked against sim/gen_km_names.py)
  report.rs   field positions in a mouse report
  sync.rs     FpgaView: the PC's copy of the FPGA's state
  record.rs   recorder, CSV
  motion.rs   strokes, features, model, stroke generator
  check.rs    delivery check and likeness statistics
  rng.rs      seeded random numbers
apps/app0, apps/app1  the programs
sim/app_bridge.py     FPGA stand-in over TCP
sim/test_apps.py      builds the apps and runs them against the stand-in
```

Build and test: `cargo build --release` and `cargo test` in `apps/`;
`pytest sim/test_apps.py --slow` for the end-to-end tests (skipped without cargo).

## app0 lane wire format (frame version 1)

`A5 5A type len payload[len] crc8`, crc8 = poly 0x07, init 0, over type+len+payload.
Little endian.

| Type | Dir | Payload |
|---|---|---|
| 0x01 HELLO | FPGA to PC | proto u8, fw u16, generation u32. On connect, about 1/s, and on every state change |
| 0x02 EPTABLE | FPGA to PC | n u8, then n x (slot, addr, ep, kind 1 kbd / 2 mouse / 3 other, configured) |
| 0x03 LAYOUT | FPGA to PC | slot u8, 4 x (bit offset u16, width u8) for buttons, x, y, wheel. An empty LAYOUT ends the set |
| 0x04 CONFIG | FPGA to PC | n x (key u8, value u32) |
| 0x10 REPORT | FPGA to PC | slot u8, kind u8, seq u16, t_us u32, report bytes as the host got them (each report the host accepted) |
| 0x11 ADD | FPGA to PC | seq u16, dx i16, dy i16, wheel i8, buttons u8, synth u8. Sent just before the REPORT with the same seq, when the relay changed or made that report; buttons = the ones held on by command; synth = the relay answered the poll itself |
| 0x20 COUNTERS | FPGA to PC | n_pkt u16, n_bad u8, n_repeat u8, n_nak u8, ovf u8 (reports dropped from the stream, stops at 255), queue u16 (report bytes waiting to be sent) |
| 0x30 GET | PC to FPGA | type u8; the FPGA answers with that frame |
| 0x31 STREAM | PC to FPGA | on u8 |
| 0x32 SET | PC to FPGA | key u8, value u32. The FPGA starts a new generation and sends HELLO |

Config keys:

| Key | Meaning | At power-up |
|---|---|---|
| 1 stream | REPORT and ADD frames on or off | off |
| 2 add_input | off: commands are still answered, none of them reaches the relay | on |
| 3 max_step | most counts added to one report, per axis (the report's own field can limit it further) | 16383 |
| 4 slot | endpoint-table entry of the mouse to add to, 8 = the first mouse found. The same choice as `km.use_mouse` | 8 |

**Keeping in sync.** app0 holds a copy of the FPGA's state tagged with the generation
it was taken at. A HELLO with a different generation drops the copy and asks for the
table, the layouts and the settings again. A different `proto` stops app0 with an error.

**Where the frames come from in the FPGA** (`rtl/app_stream.v`):

- REPORT at high speed: the bytes on their way to the host, after anything was added,
  kept when the host ACKs. At full and low speed: the parser's live stream, kept when
  the packet was good and not a repeat (nothing is added at those speeds).
- ADD: what `rtl/hid_add_input.v` put into that report: X, Y, wheel and held buttons.
  Added horizontal scroll is not in the frame; a report that only had horizontal scroll
  added shows as changed (or made) with zeros. It is in the REPORT bytes.
- EPTABLE: the parser's endpoint table. LAYOUT: the field positions `rtl/hid_desc.v`
  worked out, one frame per mouse entry.
- A report's bytes wait in a 2048-byte FIFO, at most 64 reports. One that does not fit
  is dropped whole and counted in `ovf`; `seq` numbers the reports that were sent, so
  it has no gaps.

Limits:

- **Speed of the port.** A mouse report costs 19 to 21 bytes on the wire, and 14 more
  when it has an ADD. What that needs:

  | Reports a second | Nothing added | Something added to every report |
  |---|---|---|
  | 1000 | 210 kbaud | 350 kbaud |
  | 8000 | 1.7 Mbaud | 2.8 Mbaud |

  The FPGA's port is at 115200 baud after reset, which carries about 500 plain reports
  a second. So app0 and app1 move it to 4 Mbaud when they connect, with MAKCU's
  baud-change frame (`apps/relaylink/src/link.rs`), and put 115200 back when they end.
  In simulation 4 Mbaud carries 8000 reports a second with an ADD on each, none
  dropped. Above what the port carries, reports are dropped and counted.
- **4 Mbaud has not been tried on a real CH343.** Whether the chip and the serial
  driver built into Windows hold that rate is not known; `COMn@baud` picks a lower one.
- **A program that ends without putting the rate back** (it crashed or was killed)
  leaves the FPGA at the fast rate. app0 and app1 still connect: the FPGA drops their
  115200 frame as line noise and both sides are at the fast rate already (simulated
  for 1.2, 2 and 4 Mbaud; below 1.2 Mbaud stray bytes reach the command decoder).
  Software that only talks at 115200 does not get through until the FPGA is reset.
- The FPGA keeps a layout for each endpoint-table entry, so the LAYOUT frames are right
  for each mouse and keyboard, two mice of different layouts included. Right after the
  chosen device is switched, one report can pass before the new layout is used.
- A full- or low-speed mouse behind a high-speed hub (split transactions): the stream
  has not been tested with one.
- `t_us` counts from the FPGA's reset and wraps after about 71 minutes; app0 extends it.
- A frame from the PC that is cut short holds the port until the missing bytes arrive.

## Movement model

`app0 train` splits a recording into strokes (an idle gap of 30 ms or more ends one)
and measures each: distance, duration, peak and mean speed, when the peak comes,
straightness, sideways bow, jitter. The model is a small text file:

- duration = a + b x log2(1 + distance), with its spread
- the mean speed profile in 32 bins, and where the peak falls
- sideways bow and jitter
- the spread of stroke distances

`app1` makes a stroke to a target from that: one step per millisecond, summing exactly
to the target. Two of the numbers (the sideways noise and the peak position) are fitted
by trial at training time: strokes are generated, measured the same way the recording
was, and corrected until they measure the same.

`app1` uploads a stroke with `km.curve` and starts it with `km.play`, so the timing is
the FPGA's, not the PC's.

## Checking

`app1 check` answers two questions from a recording and the log of what was sent:

1. **Delivery.** Did every count that was sent arrive exactly once? Compares the totals
   and reports lost or doubled movement. Exit code 2 if not exact.
2. **Likeness.** Do the added strokes measure like the real ones? A two-sample
   Kolmogorov-Smirnov test per feature; it names the feature that differs most.

The likeness result only says how the added strokes compare with the real strokes *in
that recording, on those eight features*. It is not a claim about what any other
software can or cannot tell apart.

## Does it fit the board

Place-and-route for the Cynthion r1.4 (LFE5U-25F, 24,288 logic cells, 60 MHz needed).
No bit-stream from any of these has been loaded onto a board.

| Build (`syn/build.py --cynthion ...`) | Logic cells | 60 MHz clock | Result |
|---|---|---|---|
| relay with adding input, no command source | 7,717 (32 %) | 72.9 MHz (seed 1: 76.4) | passes |
| `--ctrl`: with the serial port, the command decoder and curves | 18,880 (78 %) | seeds 1 to 3: 64.9, 64.0, 64.2 MHz | passes on all 3 |
| `--ctrl --stream`: with the app0 lane as well, before the three rows below | 20,640 (85 %) | seeds 1 to 13: 61.3, 66.0, 61.5, 61.5, 63.3, 60.1, 63.2, 62.2, 61.8, 61.3, 58.0, 61.9, 63.3 MHz | passes on 12 of 13 seeds; the default (2) has the most room. Seed 11 misses |
| the same, with adding input for a mouse plugged straight in (`rtl/fsls_add.v`) | 21,791 (90 %) | seeds 1 to 5: 61.7, 63.3, 59.9, 62.9, 61.0 MHz | passes on 4 of 5; seed 3 misses |
| the same, with 12-bit X/Y and horizontal scroll | 21,648 (89 %) | seeds 1 to 5: 60.1, 63.1, 63.6, 61.6, 60.8 MHz | passes on all 5 |
| the same, with four corrections to the two (the present build) | 21,896 (90 %) | seeds 1 to 5: 59.6, 61.9, 61.8, 62.3, 63.2 MHz | passes on 4 of 5; seed 1 misses, the default (2) passes |

The 240 MHz clock was met in every one of these builds. `--seed N` picks the seed; a
build counts only if its own report says the clocks were met.

Up to 20,640 cells the full build went through three states (the larger builds in the
rows above have been tried on five seeds only):

| State | Seeds meeting 60 MHz |
|---|---|
| before adding input behind a hub was built | 5 of 7 |
| with it, nothing else changed | 2 of 13 |
| after the changes below | 12 of 13 |

What moved it from 2 to 12, none of it a change to what the relay does on the wire:

| Change | Why it helps |
|---|---|
| a register between the packet sources and the parser | the parser starts from flip-flops instead of behind the FIFO's read and a selector; it sees every packet one clock later |
| a register between the parser and the report-descriptor reader | "this packet was good" was decided and acted on by the reader in one clock; the reader now hears it one clock later, all five of its inputs together |
| the report rewrite folds each changed byte into its checksum one clock after the byte has passed | the byte path no longer has the checksum behind it; the checksum bytes that go out are the same |
| the placer is told to weigh timing more (`CTRL_PNR` in `syn/build.py`, used with `--ctrl`) | no logic changes; with the placer's own defaults the same logic met 60 MHz on 4 of the 5 seeds tried |

The relay's byte path does not go through the parser or the descriptor reader, so the
first two move nothing on the wire: those two hear each packet one 60 MHz clock (17 ns)
later than before, and so does everything that takes its facts from them (the report
stream, the endpoint table, and the "that report was good" the adding-input logic waits
for behind a hub). The third was checked by running the old and the new rewrite side by
side on the same random packets and comparing every output on every clock: 6 million
clocks, 155,000 packets, no difference; a deliberately broken copy was caught after
1,493 clocks. The whole test suite was run again after all four.

The full build did not fit at first (24,740 cells, 101 %). What made room, without
changing what the design does:

| Change | Cells saved (full build) |
|---|---|
| the command decoder's list of held keys is written in one place instead of in every command that presses a key | about 3,200 |
| the multiplier behind `km.ep()` replaced by shifts and adds (it was also the slowest path) | about 270 |
| held keys kept in a 16 x 16 memory instead of 256 flip-flops; reply strings from a table; a narrower adder in `km.play` | about 810 |
| the serial port's receive and send buffers give their byte out of a register (for speed, not size) | about 50 |

Each of these was checked by running the old and the new logic side by side on the
same random input and comparing every output on every clock: the decoder over 12.8
million clocks (about 410,000 reply bytes, 17,800 key events), the buffer over 3
million. The scripts for that need a copy of the old source and are not in the tree;
`sim/test_km.py` has a test of the held-key commands instead.

`--no-medius` (the decoder without its Medius binary format) no longer makes the build
smaller: 20,593 cells against 20,409, which is inside the run-to-run variation of
synthesis. In a build without Medius, a Medius frame is not understood and not
answered, and some of its bytes can be taken for the start of a text command. Do not
send them to such a build.

## Tests of the FPGA side (`sim/test_app_stream.py`)

| Test | What it shows |
|---|---|
| table, layout, settings, counters | each GET is answered with the right bytes; a changed table is a new generation |
| settings | max_step, slot and add_input change what goes to the relay; a frame with a bad CRC changes nothing |
| sharing the port | commands, app0 frames and Medius frames mixed on one port all arrive, and the replies are whole |
| reports, full speed | good reports are streamed, bad ones and repeats are not; time stamps in microseconds |
| reports, high speed | CRC bytes left off, un-ACKed reports left out, ADD in front of a changed or made report |
| too many reports | 300 reports about 300,000 a second (one every 198 clocks) through 4 Mbaud: 83 arrive whole and in order, 217 are counted as dropped, and it recovers |
| an 8 kHz mouse | 200 reports at 8000 a second, an ADD with each (33 bytes together), through 4 Mbaud: all 200 arrive in order, none dropped |
| build without Medius | text commands and app0 frames work as before; a Medius frame does nothing |
| whole relay, high speed | host, mouse, relay and control link together: 15 reports, 8 with added input; the stream equals what the host got, and app0 reads the same from it |
| whole relay, full and low speed | the stream equals the mouse's reports |

## Tests of the apps (against the stand-in)

| Test | What it shows |
|---|---|
| status and settings | app0 syncs, sees its own change after a SET, clear error with nothing listening |
| idle mouse | a plain move arrives in one report; a move spread over 400 ms arrives in small steps over about 0.4 s |
| record, train, play, check | 8 strokes played while the simulated hand moves: delivery exact, totals agree |
| lost / doubled movement | with the stand-in dropping or repeating a step, the check says "NOT exact" |
