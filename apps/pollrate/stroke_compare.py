"""Compare a replayed stroke, recorded on the wire, with the stroke it was made from.

    python stroke_compare.py PREFIX.want.csv replay.bin

Lines the two up report by report and says where they differ: number of reports, the
movement in each, which carry no movement, and how far each report's time is from the
original (in beats of 125 microseconds, the mouse's polling period).
"""

import collections
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from wiredec import reports  # noqa: E402


def main():
    want = [tuple(int(v) for v in l.split(",")) for l in open(sys.argv[1]) if l.strip()]
    got = reports(sys.argv[2])
    # the replay: the run of relay-made reports after the last pause before the play
    made = [r for r in got if r[3]]
    if not made:
        sys.exit(f"no relay-made reports in the recording ({len(got)} reports in all)")
    t0 = made[0][0]
    have = [(r[0] - t0, r[1], r[2]) for r in made]
    others = len(got) - len(made)
    print(f"original: {len(want)} reports, {sum(1 for w in want if w[1] == 0 and w[2] == 0)} with no movement, "
          f"total ({sum(w[1] for w in want):+d},{sum(w[2] for w in want):+d}), {want[-1][0] / 1000:.1f} ms")
    print(f"replay:   {len(have)} reports, {sum(1 for h in have if h[1] == 0 and h[2] == 0)} with no movement, "
          f"total ({sum(h[1] for h in have):+d},{sum(h[2] for h in have):+d}), {have[-1][0] / 1000:.1f} ms"
          f"   (reports of the mouse's own in the recording: {others})")
    n = min(len(want), len(have))
    same = sum(1 for a, b in zip(want, have) if a[1:] == b[1:])
    print(f"report by report, same movement in the same place: {same} of {n}")
    if len(want) == len(have):
        beat = lambda us: int(round(us / 125.0))
        off = collections.Counter(beat(b[0]) - beat(a[0]) for a, b in zip(want, have))
        print("time of each report against the original, in beats: " +
              "  ".join(f"{k:+d}: {v}" for k, v in sorted(off.items())))
        gw = collections.Counter(beat(b[0] - a[0]) for a, b in zip(want, want[1:]))
        gh = collections.Counter(beat(b[0] - a[0]) for a, b in zip(have, have[1:]))
        keys = sorted(set(gw) | set(gh))[:14]
        print("gaps between reports, in beats   " + " ".join(f"{k:>5}" for k in keys))
        print("  original                       " + " ".join(f"{gw[k]:>5}" for k in keys))
        print("  replay                         " + " ".join(f"{gh[k]:>5}" for k in keys))
    else:
        # find the first place they part
        for i, (a, b) in enumerate(zip(want, have)):
            if a[1:] != b[1:]:
                print(f"first difference at report {i}: original {a}, replay {b}")
                break


if __name__ == "__main__":
    main()
