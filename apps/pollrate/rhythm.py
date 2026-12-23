"""The rhythm of a mouse, from wire recordings (app0 record ... CSV): one line per recording.

    python rhythm.py label=recording.csv [label=recording.csv ...]

For each: the beat (the commonest time between two reports), how many reports a second
while moving, how the gaps are spread, how big the steps are, and what the mouse does with
reports that carry no movement: how often there are any, how often a single skipped beat
is filled with one, and how often one follows the last movement before a pause.
"""

import collections
import sys


def load(path):
    out = []
    for line in open(path):
        f = line.strip().split(",")
        if f[0].isdigit():
            out.append((int(f[0]), int(f[4]), int(f[5]), int(f[6])))
    return out


def summarize(label, path):
    r = load(path)
    if len(r) < 50:
        return f"{label}: only {len(r)} reports"
    gaps = [b[0] - a[0] for a, b in zip(r, r[1:])]
    short = [g for g in gaps if g < 50_000]
    beat = collections.Counter(125 * ((g + 62) // 125) for g in short).most_common(1)[0][0]
    n = lambda us: (us + beat // 2) // beat
    h = collections.Counter(min(n(g), 9) for g in short)
    tot = sum(h.values())
    moving = lambda x: bool(x[1] or x[2] or x[3])
    empty = sum(1 for x in r if not moving(x))
    mags = sorted(max(abs(x[1]), abs(x[2])) for x in r if moving(x))
    q = lambda p: mags[min(len(mags) - 1, int(p * len(mags)))] if mags else 0
    mv = [i for i, x in enumerate(r) if moving(x)]
    skip1 = fill1 = pause = tail = 0
    for a, b in zip(mv, mv[1:]):
        g = n(r[b][0] - r[a][0])
        if g == 2:
            skip1 += 1
            fill1 += b - a > 1
        elif g >= 8:
            pause += 1
            tail += b - a > 1
    lines = [f"== {label}: {len(r)} reports, beat {beat} us, {len(short) / sum(short) * 1e6:.0f} a second while moving",
             "   gaps in beats: " + "  ".join(f"{k if k < 9 else '9+'}:{h[k] / tot:.0%}" for k in sorted(h) if h[k] / tot >= 0.005),
             f"   step per moving report: median {q(.5)}, 90% {q(.9)}, 99% {q(.99)}, largest {mags[-1] if mags else 0}",
             f"   reports with no movement: {empty / len(r):.1%}"
             + (f";  a single skipped beat is filled with one {fill1 / skip1:.0%} of the time ({skip1} cases)" if skip1 else "")
             + (f";  one follows the last movement before a pause {tail / pause:.0%} of the time ({pause} cases)" if pause else "")]
    return "\n".join(lines)


if __name__ == "__main__":
    for a in sys.argv[1:]:
        label, _, path = a.partition("=")
        print(summarize(label, path))
