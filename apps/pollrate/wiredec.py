"""Decode a raw recording of the relay's report stream (app0 lane frames, docs/APPS.md)
and describe the reports the PC was given.

    python wiredec.py recording.bin [...]

Frames are  A5 5A type len payload crc8;  REPORT (0x10) carries the report bytes as the
host got them with the FPGA's own time in microseconds, and ADD (0x11), sent just before
the REPORT with the same number, says what the relay added and whether it made the report
itself.  Field positions are those of the mouse this was written for (16-bit x at byte 2,
16-bit y at byte 4); they are in the LAYOUT frame for any other.
"""

import collections
import struct
import sys


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def frames(raw):
    i, n = 0, len(raw)
    while i + 5 <= n:
        if raw[i] == 0xA5 and raw[i + 1] == 0x5A:
            ln = raw[i + 3]
            end = i + 4 + ln
            if end < n and crc8(raw[i + 2:end]) == raw[end]:
                yield raw[i + 2], raw[i + 4:end]
                i = end + 1
                continue
        i += 1


def reports(path, x_at=2, y_at=4):
    raw = open(path, "rb").read()
    out, add = [], {}
    for typ, p in frames(raw):
        if typ == 0x11 and len(p) >= 9:
            seq, dx, dy, wh, btn, synth = struct.unpack_from("<HhhbBB", p)
            add[seq] = (dx, dy, synth)
        elif typ == 0x10 and len(p) >= 8 + y_at + 2:
            slot, kind, seq, t = struct.unpack_from("<BBHI", p)
            if kind != 2:                   # only the mouse: a keyboard or vendor channel
                continue                    # on the same device has reports of its own
            body = p[8:]
            x, = struct.unpack_from("<h", body, x_at)
            y, = struct.unpack_from("<h", body, y_at)
            a = add.pop(seq, (0, 0, 0))
            out.append((t, x, y, a[2], a[0], a[1]))
    return out


def describe(path, x_at=2, y_at=4):
    r = reports(path, x_at, y_at)
    print(f"\n== {path}: {len(r)} reports")
    if len(r) < 3:
        return
    beat = lambda us: (us + 62) // 125
    gaps = [b[0] - a[0] for a, b in zip(r, r[1:])]
    short = [g for g in gaps if g < 50_000]
    made = sum(1 for x in r if x[3])
    empty = sum(1 for x in r if x[1] == 0 and x[2] == 0)
    mags = sorted(max(abs(x[1]), abs(x[2])) for x in r)
    q = lambda v, p: v[min(len(v) - 1, int(p * len(v)))]
    print(f"  {len(short) / max(1, sum(short)) * 1e6:.0f} reports a second while moving; "
          f"made by the relay itself: {made} ({made / len(r):.0%}); with no movement: {empty} ({empty / len(r):.0%})")
    print(f"  movement per report: median {q(mags, .5)}, 99% {q(mags, .99)}, largest {mags[-1]}; "
          f"total ({sum(x[1] for x in r):+d}, {sum(x[2] for x in r):+d})")
    h = collections.Counter(min(beat(g), 17) for g in short)
    tot = sum(h.values())
    print("  time between reports, in beats of 125 us: " +
          "  ".join(f"{k if k < 17 else '17+'}:{h[k] / tot:.0%}" for k in sorted(h) if h[k] / tot >= 0.005))
    on_ms = sum(1 for g in short if g >= 900 and abs(g / 1000 - round(g / 1000)) < 0.06)
    print(f"  gaps of a millisecond or more that are whole milliseconds (+-60 us): {on_ms} of "
          f"{sum(1 for g in short if g >= 900)}")


if __name__ == "__main__":
    # --x N --y N: byte positions of the 16-bit x and y in this mouse's report (LAYOUT frame)
    opt = dict(zip(sys.argv[1:], sys.argv[2:]))
    skip = {i for i, a in enumerate(sys.argv) if a in ("--x", "--y")} | {i + 1 for i, a in enumerate(sys.argv) if a in ("--x", "--y")}
    for i, f in enumerate(sys.argv):
        if i and i not in skip:
            describe(f, int(opt.get("--x", 2)), int(opt.get("--y", 4)))
