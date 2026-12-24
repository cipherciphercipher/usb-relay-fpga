# Commands

The command decoder (`rtl/km_cmd.v`) understands the MAKCU text commands, the MAKCU
baud frame and the Medius binary frames on one byte stream. This page lists what each
command does here.

Status: tested in simulation (`sim/test_km.py`, `sim/test_ctrl_link.py`). On a board,
over the USB command port (docs/HARDWARE-BRINGUP.md), these have run: `km.version`,
`km.move`, `km.step`, `km.curve`, `km.play`, `km.echo`, `km.buttons`. The rest has not.

A text command ends at `)`. `km.move(10,-5)`, `.move(10,-5)` and `move(10,-5)` are the
same. A command with no arguments reads the value back. Replies end with `>>> `.

Replies never hold a command back. If the program on the second PC stops reading them,
they fill the FPGA's buffer (about 450 bytes) and later ones are not sent, as on a
serial line nobody reads; every command still runs at once. When the program reads
again it gets whole replies only, and a button change that happened meanwhile is
reported once, with the latest state (`sim/test_km.py`).

## Mouse

| Command | What it does |
|---|---|
| `km.move(x,y)` | add relative movement; it goes out in the next report |
| `km.move(x,y,ms)` | same, spread evenly over `ms` milliseconds (up to 1000) |
| `km.move(0,0)` | one report with no movement in it, in place of the mouse's next NAK (see "Timed steps") |
| `km.move_now(x,y)` | add movement, never spread |
| `km.wheel(n)` | add scroll steps |
| `km.pan(n)` | add horizontal scroll steps. Only for a mouse whose report has an 8-bit horizontal scroll byte; on any other mouse it does nothing |
| `km.left(1)` `km.left(0)` | press / release; also `right`, `middle`, `side1`, `side2` (`ms1`, `ms2`) |
| `km.left()` | 1 if the button is down, real or added |
| `km.click(button)` | press and release |
| `km.lock_ml(1)` | block the real left button; also `lock_mr`, `lock_mm`, `lock_ms1`, `lock_ms2` |
| `km.lock_mx(1)` | block real movement on X; also `lock_my`, `lock_mw`, and one direction only: `lock_mx+`, `lock_mx-` and so on |
| `km.moving()` | 1 while added movement is still waiting to go out |
| `km.buttons()` | button stream mode (kept as a setting) |

## Keyboard

| Command | What it does |
|---|---|
| `km.down(key)` `km.up(key)` | press / release a key; `key` is a usage number, a letter in quotes, or a name such as `enter`, `ctrl`, `f5` |
| `km.press(key)` | press and release |
| `km.multidown(a,b,…)` `km.multiup(…)` `km.multipress(…)` | several keys |
| `km.string("text")` | type the text |
| `km.isdown(key)` | 1 if an added press of the key is held |
| `km.mask(key,1)` | block the real key |
| `km.init()` | release everything that was added |

## Curves (not MAKCU)

Movement stored in the FPGA and played back with exact timing (`rtl/curve_render.v`).
The store holds 2048 steps. A step is "move (dx, dy) evenly over dt microseconds",
dt up to 4095, dx and dy from -2048 to 2047.

| Command | What it does |
|---|---|
| `km.curve(i,dt_us,dx,dy)` | write step `i` |
| `km.play(first,count)` | play `count` steps from `first` |
| `km.play()` | 1 while playing |
| `km.stop()` | stop playing and drop what is left |

A fifth argument of 1 with `dx = dy = 0` makes the step end in a report with no movement:
`km.curve(i,dt_us,0,0,1)`. (It is stored as dx = -2048, so a move may use -2047 to 2047.)

## Timed steps (not MAKCU)

A plain `km.move` goes out in the next report after it arrives, and each one in a report
of its own (up to four wait their turn), so its timing is the second PC's: a move every few milliseconds shows as one lump every few milliseconds. A
timed step is played by the FPGA on its own clock instead, one after another, however the
commands arrive. Send them a few milliseconds ahead of when they are due.

| Command | What it does |
|---|---|
| `km.step(dt_us)` | wait `dt_us` microseconds (1 to 65535) |
| `km.step(dt_us,dx,dy)` | move (dx, dy) spread evenly over `dt_us`; one count comes when the time is up |
| `km.step(dt_us,0,0)` | wait, then one report with no movement |

For several counts in one report, wait first and then give them a step of 1 microsecond:
`km.step(374)` `km.step(1,3,-1)`.

While a step is being played the decoder reads no further command; what is sent ahead
waits in the command port's buffer (about a kilobyte on the USB command port). A command
of a few bytes reaches the FPGA in about 4 microseconds a byte, so steps that are far
shorter than their own text takes to arrive cannot be played on time.

A report with no movement is what some mice send when the sensor saw motion too small
for a count. The relay only makes one where the mouse itself is silent, and a report of
the mouse's own that arrives first uses the request up. They are not made behind a hub.

## Choosing the device (not MAKCU)

For several devices behind a hub. The relay keeps a table of the HID endpoints it has
seen, 8 entries.

| Command | What it does |
|---|---|
| `km.ep(i)` | entry `i` as kind × 100000 + address × 100 + endpoint; kind 1 keyboard, 2 mouse, 3 other HID, 0 empty |
| `km.use_mouse(i)` | add mouse input to entry `i`; `-1` = the first mouse found (default) |
| `km.use_kbd(i)` | same for keyboard input |
| `km.use_mouse()` | the chosen entry, 8 = first found |

## Other

| Command | What it does |
|---|---|
| `km.version()` | `km.MAKCU` |
| `km.echo(n)` `km.baud(n)` `km.screen(w,h)` `km.silent(n)` | settings, kept and read back |
| `km.autorelease(ms)` | release everything added after this much silence (up to 300000 ms) |
| `km.heartbeat()` | restarts that timer, no reply |

## Known names that answer ERR

Recognised so that a script fails clearly, but not built:
`tilt`, `turbo`, `catch_*`, `remap*`, `invert_x`, `invert_y`, `swap_xy`, `keys`,
`keyboard`, `stream`, `axis`, `mouse`, `controller*`, `device`, `help`, `info`, `fault`,
`reboot`, `serial`, `log`, `bypass`, `hs`, `led`.

## Building without Medius

`syn/build.py --cynthion --ctrl --no-medius` leaves the Medius binary format out of the
decoder (parameter `MEDIUS` of `rtl/km_cmd.v`); MAKCU text is unchanged. It does not
make the build measurably smaller (docs/APPS.md), so there is no reason to use it for
room. Simulated (`sim/test_app_stream.py`); the default is with Medius.

## Not built behind the decoder

| Command | Decoder | What reaches the host |
|---|---|---|
| media keys | accepted | nothing: only the keyboard page is added |
| `km.moveto(x,y)`, `km.getpos()` | work on the decoder's own count of added movement | the difference as relative movement; the real cursor position is not known to the relay |
| keys, with a keyboard plugged straight in at full or low speed | accepted | nothing: only a mouse is covered there ([ADDING-INPUT-DESIGN.md](ADDING-INPUT-DESIGN.md)) |
