# Adding input on top of the relay: design

This page was the plan; the table says how much of it is now built. "Tested" means in
simulation. What has run on a board is in section 9 and in docs/HARDWARE-BRINGUP.md: the
relay itself, and adding movement to a high-speed mouse plugged straight in. Nothing else
on this page has.

The plan said to hold adding input until the relay had been checked on a real
Cynthion. It was built before that check; the check came later (December 2026).

| Part | State |
|---|---|
| Reading the report layout from the HID descriptor (`rtl/hid_desc.v`) | built, tested |
| Changing a report as it passes, high speed (`hid_hs_rewrite`) | built, tested: mouse movement, wheel, buttons; keyboard keys |
| Every count exactly once, also with NAK, damaged reports and lost ACKs | tested |
| Idle device: the relay answers the poll itself (`hid_hold`) | built, tested: mouse and keyboard, lost ACK of a made report |
| Choosing the device and endpoint behind a hub (`km.use_mouse`, `km.use_kbd`) | built, tested with two high-speed mice behind a high-speed hub, switching back and forth. The relay keeps the last report, its length and the DATA0/DATA1 position of all 8 endpoints it knows, so a device chosen while it sits still is answered for at once. The report layout is kept for each endpoint-table entry, and the relay uses the one belonging to the chosen mouse or keyboard, so two mice with different layouts, and a keyboard with separate boot and NKRO interfaces, are handled; a new layout is taken only between reports, and an entry whose descriptor the PC never read uses the boot layout. Right after the chosen device is switched, one report can pass before the new layout is used. |
| A limit on the counts added to one report (`max_step`, set from app0) | built, tested |
| Telling the PC what passed and what was added (`rtl/app_stream.v`, [APPS.md](APPS.md)) | built, tested in simulation. Part of the board build with `--ctrl --stream`: 90 % of the FPGA, 60 MHz met on 4 of the 5 seeds tried, see APPS.md |
| Full-speed or low-speed mouse plugged straight in (`rtl/fsls_add.v`) | built, tested in simulation (`sim/test_add_fsls.py`): movement, wheel, horizontal scroll, buttons, also while the mouse is idle. Not keyboards. See "Plugged straight in" below. |
| Devices behind a high-speed hub that are themselves full or low speed (split transactions) | built, tested in simulation with a full-speed mouse, a low-speed mouse and a low-speed keyboard (`sim/test_add_split.py`): movement, wheel, buttons, keys; idle device; the host not getting a packet and asking again. A report the hub hands over in two pieces (MDATA) is passed as it is, and what was waiting goes into a later report. See "Behind a high-speed hub" below. |
| 12-bit X and Y packed into three bytes (X on a byte, Y four bits into the next one) | built, tested in simulation on all three kinds of link (`sim/test_add_p12.py`): high speed, behind a high-speed hub, plugged straight in. Up to 1,023 counts per report and axis. |
| Horizontal scroll (`km.pan`) | built, tested in simulation on all three kinds of link (`sim/test_add_pan.py`), for a mouse whose report has an 8-bit horizontal scroll byte (AC Pan) in the report with X and Y. Up to 127 counts per report. On a mouse without that byte the command does nothing. |
| A command for a field the mouse does not have (wheel, horizontal scroll, or X/Y in a layout that is not handled) | does nothing, makes no report, and does not count as "something is waiting" |
| Other fields that are not whole bytes (10-bit X/Y, 12-bit fields arranged differently), a horizontal scroll field wider than 8 bits, media keys | **not built**. X and Y of such a mouse are left alone; its buttons and wheel still work. |
| Commands (`rtl/km_cmd.v`, [KM-COMMANDS.md](KM-COMMANDS.md)) and curves (`rtl/curve_render.v`) | built, tested |
| WinUSB control interface on AUX | **not built**; the control link is the CH343 serial port ([CH343-LINK.md](CH343-LINK.md)) |

Cost of the high-speed path: the device-to-host stream passes two extra registers, 16
high-speed bit times, whether or not anything is added.

## Plugged straight in (full and low speed)

After the host polls the mouse, and only when something is waiting to be added, the
relay does not copy the mouse's answer line by line. It reads it bit by bit, adds to the
fields as they pass, and sends it again a few bit times later with its own bit stuffing
and a corrected CRC.

| Limit | Value |
|---|---|
| How far behind the mouse the copy is | at most 7 bit times |
| Latest start after the host's poll | 13 bit times; the host gives up at 16 |
| Keyboard | not covered |
| A sum that does not fit its field | no saturation: it wraps round. That holds for 8-, 12- and 16-bit fields. It needs the mouse's own value and the added one to point the same way and together pass the end of the range (more than 127 for an 8-bit field) |
| Size and timing of the board build (`--cynthion --ctrl --stream`) | 21,896 of 24,288 cells (90 %), with 12-bit X/Y and horizontal scroll in it. This section is about 1,150 of that (530 for the idle mouse). 60 MHz met on 4 of the 5 seeds tried, the default seed 2 at 61.9 MHz; numbers in APPS.md. |
| Blocking one direction of an axis | not covered (both directions works) |
| Report stream to the PC (`app_stream`) | shows the mouse's own report, without what was added |

Two things can go wrong with timing, and both recover without losing or doubling
movement:

| What | Why | What happens |
|---|---|---|
| The host gets one bad packet | the changed report needs fewer stuffed bits than the mouse's and the head start runs out: 6 or more fewer at full speed, 7 or more at low speed (a report that is nearly all ones changed to nearly all zeros), or fewer than that if a slow mouse left a smaller head start | the mouse's resend is passed unchanged; the movement goes into a later report |
| The mouse misses the host's ACK | the added value needs more stuffed bits, so the ACK is late | the mouse sends the report again, the host throws it away, nothing is added to it |

### Idle mouse

A mouse that is not moving answers NAK. When there is movement, wheel or a button change
to deliver, the relay sends a report in place of that NAK: the mouse's report ID and last
real button byte, every other field 0, plus what is added.

No time is written into the design. The relay measures what it needs on the bus:

| Measured | From | Used for |
|---|---|---|
| Frame length | one SOF to the next (low speed: keep-alive to keep-alive) | at most one made report per frame |
| Report time | the host's poll to its ACK, on the mouse's own last report | a report is only made if 1.5 times this is left before the next SOF |

| Question | Answer |
|---|---|
| What must have happened first | one real report from the mouse, delivered, since it was configured |
| DATA0/DATA1 | a made report moves the host one step ahead of the mouse, so later real reports have their PID swapped on the way up |
| What puts it back | SET_CONFIGURATION, SET_INTERFACE, CLEAR_FEATURE to the endpoint |
| The host's ACK for a made report | reaches the mouse, which ignores a handshake it is not waiting for |
| That ACK is lost on the way | the host throws one report away and both sides are in step again |
| The mouse answers STALL instead | the host gets one bad packet, then the STALL on its next poll; no more reports are made until the mouse sends a real one |

## Behind a high-speed hub

A full- or low-speed mouse plugged into a high-speed hub is reached through the hub
(split transactions). The relay's own link is high speed, so this uses the same
byte path as a high-speed mouse; only the bookkeeping differs.

What the host does for one poll:

| Step | Host sends | Hub answers |
|---|---|---|
| start | SPLIT (start) + IN | nothing |
| later, once or more | SPLIT (complete) + IN | the mouse's report (DATA0/DATA1), or NAK (the mouse had none), or NYET (not ready), or MDATA (first piece of a report) |

The host sends no ACK: the hub has already ACKed the mouse. Three things follow.

| Question | Straight high-speed mouse | Behind a hub |
|---|---|---|
| When does a report count as delivered? | the host's ACK | the report was good and new (the parser's check of the device's packet); for a report the relay made, the end of that report |
| When is the added movement taken off the waiting total? | at the ACK | at the host's next start-split to that endpoint. Until then the same amount goes into the report again if the host asks again |
| Idle device | the relay's report replaces the mouse's NAK, and the host's ACK is kept from the mouse | the relay's report replaces the hub's NAK; there is no ACK to keep back. If the host asks again in the same poll it gets the same report, whatever the hub answers that time |

Limits:

- A report that the hub returns in two pieces (it crossed a microframe boundary on the
  slow side) is not changed. This happens more with low-speed devices, whose reports
  take longer on the wire. The amount waits for the next whole report or goes out in a
  report of the relay's own.
- "Movement waiting" (`km.moving` and the like) stays set until the host's next poll,
  one polling interval longer than with a straight high-speed mouse.
- The SPLIT packet's own checksum is not checked by the relay; the hub checks it.
- How long a real hub keeps an answer for a host that asks again is the hub's business.
  The simulated hub keeps it until the next start-split. Not tried on a real hub.

## Starting point

The relay is a true pass-through. At Low and Full Speed it repeats the bus bit by bit
(about 50 ns each way). At High Speed it forwards bytes through a small FIFO. It cannot
hold a packet back and still answer the PC in time, so adding input has to work without
buffering whole packets.

## 1. Knowing the mouse's report layout (parsing)

- The relay already sees the PC enumerate the mouse. A state machine reads the
  configuration descriptor and the HID report descriptor directly as they stream past.
  Nothing is copied or stored.
- It keeps only the results: which endpoint carries the reports and, per report ID, the
  bit position and width of X, Y, wheel and each button.
- No CPU, and no map supplied or overwritten by the second PC. The FPGA parses every
  mouse itself.

## 2. Mouse is moving: add to the report as it passes

- USB sends each field lowest bit first, so adding the extra amount is a one-bit
  serial adder with a carry. It adds no delay.
- The packet's CRC16 is recomputed on the fly and replaces the last 16 bits.
- Bit stuffing can change the packet's length by a bit or two, so the output runs
  through a delay of a few bits.
- Open problem: saturation. To clamp at the field's limit instead of wrapping, the top
  bit must be known before the bottom bit is sent. With 16-bit fields the added step
  can be capped so overflow cannot realistically happen. With 8-bit fields it can.
  Options: hold the field back 8 bits (costs most of the Full Speed time budget), or
  skip adding on any report after a very large real movement.

## 3. Mouse is idle: answer the poll ourselves

- When the mouse is idle it answers NAK, so there is no report to add to.
- If added input is waiting and the mouse has been idle for the last few polls, the
  relay does not pass that one poll to the mouse. It answers the PC itself with a report
  built from the map: added X/Y/wheel, and the buttons as the mouse last reported them.
- The PC's ACK for that packet is absorbed and not passed to the mouse.
- The DATA0/DATA1 toggle seen by the PC is now one step ahead of the mouse's, so the
  relay flips the toggle on real reports until the two line up again.
- The mouse loses nothing: it keeps its own movement until the next poll.
- This is the only place the relay stops being a pure pass-through, and only for the
  packets it creates.

## 4. Buttons

- Added press: OR into the passing report, or sent as in section 3 if idle.
- Block (lock): AND the bit out of every passing report.
- Added and real buttons are tracked separately, so releasing one never releases
  the other.

Sections 2 and 3 are written for Low and Full Speed. High Speed mice (all 2k, 4k and 8k
mice) need a different method: section 7.

## 5. Control from the second PC

Dual mode. The main mode is WinUSB on the middle PHY with 4 bulk
endpoints (RX/TX for app0, RX/TX for app1); the USB IDs do not matter. The second mode
is legacy CH343 for old MAKCU software (section 8). The intended way to use it is your
own software on WinUSB; legacy mode is only for software that cannot be changed.

- **Port.** The control interface uses the middle PHY, AUX. So AUX goes to the second PC,
  and the relay uses CONTROL (to the game PC) and TARGET-A (to the mouse). CONTROL is
  normally the debug controller's, used to load the FPGA: the design takes it over while
  it runs and gives it back when the PROGRAM button is pressed, so the board can always
  be reloaded. The relay build already uses this layout, with AUX held in reset until
  the control interface is built.
- **WinUSB, no serial.** The device carries Microsoft OS 2.0 descriptors (a BOS
  descriptor plus a descriptor set with compatible ID `WINUSB`), so Windows binds its
  built-in WinUSB driver on first plug-in with no driver install and no INF. The USB
  vendor and product IDs are not used to find it.
- **4 bulk endpoints, two apps.** Two pairs, one per program on the
  second PC. rx and tx are from the FPGA's side (rx = PC to FPGA, tx = FPGA to PC).

  | App | Program on the second PC | Endpoint | Direction | Carries |
  |---|---|---|---|---|
  | app0 | FPGA app | EP1 rx (OUT) | PC to FPGA | tunables, scripts, curves for the renderer |
  | app0 | FPGA app | EP2 tx (IN) | FPGA to PC | replies, status, the parsed map |
  | app1 | adding-input software | EP3 rx (OUT) | PC to FPGA | moves, wheel, button press/release/lock, clicks |
  | app1 | adding-input software | EP4 tx (IN) | FPGA to PC | real button changes, queue level |

  app1's endpoint numbers (3 and 4) are assumed, following app0's pattern; to confirm.
- **Lanes.** Each rx/tx pair is a lane, and lanes share nothing: each has its own queue
  and its own USB interface (its own WinUSB descriptor). Windows lets only one program
  open a WinUSB interface at a time, so separate interfaces let the FPGA app and the
  adding-input software talk at the same time without waiting on each other.
- **More lanes.** USB allows up to 15 OUT and 15 IN endpoints besides endpoint 0, so up
  to 15 lanes, and as many programs at once. The design starts with two and keeps the
  lane logic generic so more can be added.
- **app0 configures the chip and sets the APIs**: tunables, scripts, curves loaded into
  RAM and played back by the renderer in step with the mouse's reports (section 6), and
  which API each adding-input lane speaks (section 8).
- **app1 is the adding-input software.** It connects over WinUSB, not a serial port, and
  asks the FPGA which APIs are available.
- **Live tuning.** Because the lanes are independent, app0 can change tunables while the
  adding-input software runs on app1, without interrupting it. A tuning program on app0
  (for example one that adjusts settings automatically from the results it sees) can
  work alongside the software. Changes on app0 apply between reports, never halfway
  through one.
- No UART anywhere. A UART is one shared, blocking stream: one program at a time, and a
  slow command holds up the next. Separate WinUSB lanes avoid both.

## 6. Moves and curves

- A move is a queue of per-report steps. A plain move is split in logic along a
  straight line.
- Curves: the second PC sends the steps, or uploads a curve to memory and the FPGA
  plays it back in step with the mouse's reports.
- Steps are timed in microseconds, not counted in reports, so a curve takes the same
  time on a 1k mouse as on an 8k one. Each report takes whatever part of the curve falls
  inside its own poll interval (1 ms at 1k, 125 us at 8k).
- Memory: block RAM inside the FPGA, 2048 steps in 4 of its 56 block RAMs
  (`rtl/curve_render.v`). The Cynthion's HyperRAM is not used.

## 7. High Speed mice (2k, 4k, 8k)

A mouse faster than 1,000 Hz has to use High Speed USB (480 Mb/s): Full Speed cannot be
polled more often than once a millisecond. An 8k mouse is polled every 125 us.

**What changes from Low and Full Speed.** At High Speed the PHY chips do the wire-level
work themselves (sync, bit stuffing, NRZI, end of packet). The FPGA sees whole bytes:
the PID, the report bytes and the two CRC16 bytes, one byte per 60 MHz clock. The relay
already forwards these through a small FIFO (`hs_channel.v`). So adding input works on
bytes, not bits, and there is no bit stuffing to absorb.

**Mouse is moving: add to the report.**

- As the mouse's DATA0/DATA1 packet on the report endpoint passes, the X/Y/wheel fields
  are found from the parsed map (bit offset and width) and the added amount is added
  byte by byte with a carry. A field that straddles two bytes is handled by shifting.
- CRC16 is recomputed over the changed bytes as they pass. The report length is known
  from the descriptor, so the position of the two CRC bytes is known in advance; they
  are replaced with the new CRC.
- If the packet turns out shorter or longer than expected, the PC sees a CRC error and
  ignores it, and the mouse sends the same report again at the next poll (its toggle did
  not advance). One report is lost, nothing is corrupted.
- **Saturation is solvable here** (open problem in section 2). Holding a field back
  until its top byte is known costs 8 to 16 bit times. At High Speed the relay has about
  544 bit times to spare per transaction, against 8.5 at Full Speed. So the sum can be
  clamped at the field's limit instead of wrapping.

**Mouse is idle: answer the poll ourselves.**

- The IN token is 3 bytes: PID, then address/endpoint and CRC5. The PID byte has
  already been forwarded by the time the endpoint is known. The relay corrupts the last
  token byte as it passes, so the mouse sees a bad token and stays silent. The relay
  then sends its own DATA packet (PID, report built from the map, CRC16) to the PC.
- A device has 192 bit times to answer at High Speed. The FPGA's own answer is ready in
  a few clocks, well inside that.
- The PC's ACK is absorbed. The DATA0/DATA1 toggle is handled as in section 3.

**What it depends on.**

- The cushion size in `hs_channel.v` is still an open question (whether 2 bytes is safe
  against underrun). Both changing bytes and corrupting a token need a byte or two held
  back, so the cushion must be settled first.
- A Full Speed or Low Speed mouse behind a High Speed hub uses split transactions. Those
  are handled, see "Behind a high-speed hub" below.

**Cost.** Roughly the same logic as the Full Speed path: a byte adder, a byte-wide
CRC16, a small packet builder. No extra RAM.

## 8. APIs, and legacy MAKCU mode (dual mode)

**APIs on the adding-input lanes (normal mode).** No translator on the second PC. app0
picks which API each adding-input lane speaks, and the FPGA decodes it in logic.

- Everything the adding-input side can do (move, wheel, button press/release/lock, clicks,
  button stream) is one set of internal commands feeding the queue in section 6.
- Each API is a small decoder between a lane's endpoints and those commands. app0 writes
  the choice; it takes effect at once, with no reload. Software on app1 asks which APIs
  are available.

  | API | What the lane accepts | Replies |
  |---|---|---|
  | Native | fixed-size binary records | binary status and button events |
  | MAKCU | `km.*` text lines ending in CR LF | MAKCU's text replies and one-byte button stream |
  | Others later | their command format | in their format |

- Cost: a text decoder is a few hundred LUTs. Several fit easily next to the relay
  (about 1,800 LUTs of the 25F's 24k).

**Legacy mode, for software that only opens a MAKCU's COM port.**
app0 can switch the control port into CH343 mode, and doing so turns app0 off. Changing
mode means reflashing the FPGA: each mode is its own FPGA configuration.

- Two configurations: WinUSB (app0, app1 and any further lanes) and legacy CH343. Both
  contain the same relay and adding-input logic; only the control port differs.
- Choosing legacy mode from app0 flashes the CH343 configuration. The control port then
  comes back as a CH343-style USB serial device, the chip a MAKCU uses, so legacy
  software finds it as it would a MAKCU. In this mode the port is only that serial
  device: app0 and the other lanes are gone.
- Going back to WinUSB is the same in reverse: reflash the WinUSB configuration with the
  board's loader (the PROGRAM button hands the port back to it). No switch-back command
  is needed inside the legacy configuration.
- Behind it sits the same MAKCU decoder as above. MAKCU's baud-switch bytes
  (`DE AD 05 00 A5 00 09 3D 00`) are recognised and dropped; there is no real baud rate.
- MAKCU decoder, first set: `km.move(x,y)`, `km.left/right/middle/ms1/ms2(0/1)`,
  `km.wheel(n)`, `km.lock_ml/mr/mm/ms1/ms2/mx/my(0/1)`, `km.buttons(0/1)` (one byte per
  change, bit 0 left, 1 right, 2 middle, 3 mouse4, 4 mouse5), `km.echo(0/1)`,
  `km.version()`. The full list and exact reply text come from MAKCU's published command
  reference; software may check the version reply word for word.
- To check before building:
  - **The CH343 driver.** If WCH's own driver is installed on the second PC, Windows uses
    it for this device instead of the built-in serial driver, and it may send the chip's
    own control requests. The port has to answer those, so they need to be known first.
  - **USB IDs in this mode.** Software that finds a MAKCU by its ID needs the CH343's ID
    (1A86:55D3), which is WCH's. Fine on your own desk, not something to hand out.

This part comes last, after the relay and the native API work.

## 9. Looking like the mouse: what was measured on a board

Sections 3 and 7 say where a made report goes. Whether it can be told from the mouse's
own depends on when it goes and what it carries, and that was measured on a Cynthion with
a mouse that can be set from 500 to 8000 Hz (wire recordings: the report stream,
docs/APPS.md; the tools are in `apps/pollrate/`).

**What a real mouse does.** At every setting the mouse is polled in every microframe and
answers on a beat of its own:

| Setting | Beat | While moving | Step per report | Reports with no movement |
|---|---|---|---|---|
| 8000 Hz | 125 us | uneven gaps when slow, most often an even number of beats | 1 to 3 counts | yes: 8% overall, a third of all reports in slow pulls |
| 4000 Hz | 250 us | 95% one beat apart | about 2 | none |
| 2000 Hz | 500 us | every beat | about 4 | none |
| 1000 Hz | 1 ms | every beat | about 7 | none |
| 500 Hz | 2 ms | every beat, plus an extra report 125 to 375 us after about 3% of them | about 14 | almost none |

A second mouse through its 1000 Hz receiver: exactly 1 ms apart (99.7%), none without
movement. So the rhythm belongs to the mouse as it is connected and set, not to "a mouse".

**What gave added input away on an idle mouse, and what was changed.**

1. *Lumps.* A plain move every millisecond from the second PC came out as one report a
   millisecond. Timed steps (`km.step`, docs/KM-COMMANDS.md) and stored curves put each
   count where it is wanted, on the FPGA's clock.
2. *No reports without movement.* An 8000 Hz mouse sends them; the relay made none.
   `km.move(0,0)`, a timed step of (0, 0) and a stored step with the fifth argument make
   one (`add_empty` from `hid_add_state` to `hid_hold`). It replaces a NAK only, never
   goes in front of a report of the mouse's own, and is not made behind a hub.
3. *Off the mouse's rhythm.* A mouse set below 8000 Hz NAKs the polls between its
   reports, and the relay answered whichever poll came first. A first version worked out
   one beat (1, 2, 4, 8 or 16 microframes) and made reports only on it; on the board, with
   a 1000 Hz mouse, 48,082 of 48,083 gaps between reports with added movement were then a
   whole number of milliseconds. That was not enough for every mouse: one at 125 or 250 Hz
   has gaps longer than it could count, and one whose reports come at uneven times (a
   receiver measured at 0.75 and 1.25 ms in turn) was given a beat of 2 microframes, four
   times its real rate.
   `hid_hold` now keeps the mouse's own gaps instead. It counts microframes (SOF packets)
   from one movement report of the mouse to the next, and stores the last 2048 such gaps
   in a block RAM, up to 126 microframes each. A gap is stored when the two reports that
   bound it both carry fast movement (4 counts or more on an axis), since a slow hand
   skips reports and that is not the mouse's rhythm, or when it and the gap before it are
   1 or 2 microframes (a mouse at 4000 or 8000 Hz, whose reports seldom carry 4 counts).
   A gap that two or more of the gaps being played fit into is taken for a pause and left
   out. Fifteen gaps in a row that do not fit what is being played (too long, or half as
   long or less) mean the mouse was set to another rate: everything is forgotten and
   learned again. When the mouse lies still the stored gaps are played back in the order
   they came, round and round, and a report is made in place of a NAK only where one of
   them ends. Until 8 gaps are known a report is made at any poll. Nothing is set per
   mouse.

   The size matters. A first build kept 64 gaps. A wireless mouse now and then sends a
   report a little late and the next one early; one such pair in a ring of 64 came round
   every 64th made report, far more often and more evenly than the mouse does it, and a
   rule that kept such gaps out made the made reports cleaner than the mouse's own. With
   2048 gaps the ring holds what the mouse did over its last second or two of fast
   movement: a rare late report comes back about as often as the mouse makes one, late
   and early ones stay together, and a stretch of uneven reports comes back as a stretch.

   On the board (docs/HARDWARE-BRINGUP.md): the movement of a hand, recorded as 5,862
   reports from a 1000 Hz wireless mouse and played back as added input with the mouse
   lying still, came out as 5,862 reports with the same counts in the same order, the
   four gaps off the millisecond in it as four gaps off the millisecond. A mouse whose
   rhythm is uneven (one set to 2000 Hz that sends some of its reports a millisecond
   apart, in runs) cannot match one recording report for report: the counts are exact,
   and every gap is one that mouse makes, but they are its remembered gaps and not the
   recording's. A full-speed mouse plugged straight in does not go through `hid_hold` and
   has no such memory.
4. *Plain moves running together.* A plain move was added to one running total, so two
   that arrived inside one of the mouse's report intervals went out as one report with
   their sum, and a program sending a move a millisecond to a 1000 Hz mouse had about
   6% of its moves merged that way (3,000 moves came out as 2,819 reports).
   `hid_add_state` now keeps up to four whole moves apart, each as large as +-2047, and
   gives each report the oldest one only. A fifth that arrives while four wait, or a
   larger one, joins the total as before; none is dropped. The same 3,000 moves now
   come out as 3,000 reports, each as sent and in order (`sim/test_add_queue.py`).
5. *A report in front of the mouse's own.* While the mouse was sending, something to be
   added went out at once on a made report, and the mouse's own report followed one poll
   later: two reports 125 us apart from a mouse that sends one a millisecond. Nothing is
   made in place of a report of the mouse's own any more. What is waiting goes into that
   report when it is handed over, and a report is made only where the mouse answers NAK.
   Found by review, shown in simulation (`sim/test_hid_hold.py`). On the board, with
   movement added for three seconds while the hand moved a 1000 Hz mouse: every count sent
   arrived inside the mouse's own reports, 3,004 reports in 3,004 ms, none made.
6. *Endpoints that are not a mouse or keyboard.* Every HID interrupt-IN endpoint used to
   be held one poll. A wireless receiver with a third endpoint for 64-byte status reports
   showed what that costs: the NAK that stands in for a report being stored starts when
   the report has ended, which for 64 bytes is at the host's time-out. About one such
   report in ten was answered too late; the host had gone on to its next packet and the
   receiver, left without its ACK, sent the report again. Only mouse and keyboard
   endpoints are held now. Any other endpoint passes straight through, unchanged and with
   the device's own timing.
7. *Long reports on the mouse's own endpoint.* Another mouse has one endpoint that
   carries both its 7-byte movement reports and 64-byte reports for its own software.
   Those are held (reports up to 64 bytes are), and their NAK goes out early, when 33
   bytes have come, where that is safe: when the endpoint is the only one in the table,
   so the host has nothing else to ask the device while the report is still arriving.
   A build that sent the NAK early on any device had the host's next packet run into the
   end of the report (seen on the board as damaged reports, about one in a thousand).
   Such a report is not the mouse moving either: only a movement report (the mouse's own
   report ID) marks time for the rhythm. Before that, each one stopped the made reports
   for a few report times and the counts came in one lump.
8. *What is not right yet.* A full-speed mouse plugged straight in, with movement added
   while the hand moves: the changed report goes to the host some bits behind the mouse's
   own (`fsls_add`), the host's ACK is late by as much, and about one report in twenty is
   sent again by the mouse. The host throws the copy away, so nothing is counted twice,
   but that report's movement arrives a millisecond later. A low-speed mouse passes
   through, but its descriptors were not read reliably on the board, so nothing is added
   to it. At 8000 Hz one text command for every report is more than the command port
   takes in, and two steps then share a report.

**The first report after loading.** A made report is the mouse's last report with the
movement replaced, so the relay can make none until the mouse has sent one. A mouse that
has not been touched since the FPGA was loaded gets nothing added until it moves once.

**A stroke played back.** One real stroke at 8000 Hz (1,473 reports, 499 of them without
movement, 1,565 ms) was stored as a curve and played with the mouse lying still: all
1,473 reports came out with the same content, 1,472 in the same microframe as in the
original and one a microframe late. Every made report had the mouse's movement-report
format; the mouse's own status reports on the same endpoint passed through untouched.

**A sender on the second PC.** The relay can hand the PC a sequence of reports that matches
a real one; whether added input looks like a hand then depends on what the second PC asks
for. A sender that spaces counts evenly does not: at 8000 Hz a hand's counts come at
uneven times, with a preference for an even number of beats between them that depends on
the mouse and on the speed. One was tried that draws the gap to the next report from the
mouse's own recorded gaps at that speed (the speed measured the same way in both: counts
over the last 40 ms), sends timed steps 5 ms ahead and keeps the total on its target.
Three seconds of it on the idle mouse, against 15 seconds of slow pulls by hand, compared
by how the gaps between moving reports are spread (0 the same, 1 nothing in common) in
each band of speed:

| Speed, counts/s | Sender against hand | Hand, first half against second |
|---|---|---|
| 700 to 850 | 0.09 | 0.16 |
| 850 to 1000 | 0.14 | 0.14 |
| 1200 to 1450 | 0.08 | 0.11 |
| 1450 to 1800 | 0.06 | 0.10 |
| 1800 to 2300 | 0.20 | 0.17 |

Reports with no movement per moving report: 0.53 to 0.62 against the hand's 0.48 to 0.60.
Reports of two or more counts: 0 to 2.8% against 0.2 to 0.4%. That is one mouse, one
recording and one measure; it says the gaps are spread alike, not that nothing else
differs.

Spacing alone was not enough. Over twenty runs the sender's speed was too even across
tenths of a second: of the variation in its speed between 1 and 50 Hz, a third lay at 6 to
14 Hz, against 0.6 to 0.67 for the hand, whose speed swells and sags several times a
second. Letting the target speed do the same, by an amount fitted to the recorded pulls,
brought it to 0.62. One difference was still measurable afterwards: three to five times
the hand's share of speed variation at 30 to 50 Hz. Making the counts arrive as evenly as
the hand's (the hand's are about twice as even over 5 ms) did not change it.

**Not measured.** Adding to a full- or low-speed mouse on a board, a mouse behind a hub,
adding to a mouse set below 8000 Hz, and any mouse other than the two above.

## Open questions

1. Is answering a poll ourselves when the mouse is idle (sections 3 and 7) acceptable,
   or must every poll reach the mouse?
2. Saturation with 8-bit fields at Low/Full Speed: hold the field back, or skip the
   report? (At High Speed it can be clamped, section 7.)
3. Settled: curves are kept in block RAM (section 6). Neither the HyperRAM nor a PMOD
   RAM is used.
4. app1's endpoints: EP3 rx and EP4 tx? Is app0's "renderer" the curve playback in
   the FPGA (section 6)?
5. Corrupting the IN token so the mouse stays silent (section 7): acceptable, or is there
   a cleaner way at High Speed?
6. Legacy CH343 mode: does it need to answer the WCH driver's own requests, or is the
   built-in serial driver enough? (Switching modes is settled: reflash.)
