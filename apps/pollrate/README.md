# apps/pollrate: measuring what a mouse really sends

Small tools used to compare added input with a real mouse (results:
docs/ADDING-INPUT-DESIGN.md section 9). Windows only where it says so.

| File | What it does |
|---|---|
| `pollrate.c` | Windows. A window that shows how many reports a second arrive from each mouse (raw input), and with `--capture <seconds> <file.csv>` writes every report with its arrival time. Raw input reaches a window that is not in front at about 125 Hz only, so keep it in front. |
| `analyze.py` | figures from a `pollrate` capture: reports a second, time between reports, step sizes, share with no movement; `--strokes` cuts it into strokes |
| `rhythm.py` | the same from a wire recording (`app0 record`): the mouse's beat, gaps in beats, step sizes, and what it does with reports that carry no movement |
| `wiredec.py` | decodes a raw recording of the app0 lane (`.bin`) into the same figures; `--x N --y N` give the byte positions of x and y for a mouse whose report is laid out differently |
| `stroke_plan.py` | turns one stroke of a wire recording into stored-curve steps (`km.curve` writes and a `km.play`), with the steps that end in a report of no movement |
| `stroke_compare.py` | compares the played-back stroke with the original, report by report |

Build `pollrate.exe` with any C compiler for Windows, for example:

    zig cc -O2 -municode -o pollrate.exe pollrate.c -luser32 -lgdi32 -Wl,--subsystem,windows

A wire recording is the better measure of the two: it has the FPGA's microsecond time of
each report as the PC took it. Windows hands raw input to a program in bunches, so its
arrival times are blurred by a few hundred microseconds; counts and totals are exact in
both.
