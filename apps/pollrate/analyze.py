"""Compare recordings made with  pollrate.exe --capture <seconds> <file.csv>.

    python analyze.py real.csv added.csv both.csv

For each file and each mouse in it: how many reports, the rate while moving, how the time
between two reports is spread, and how big the movements are.  Reports that come at the
mouse's own rhythm sit on whole multiples of its polling period; anything faster than that
period, or a second mouse appearing, is what would give added input away.
"""

import sys


def load(path):
    names, rows = {}, []
    for line in open(path, encoding="utf-8", errors="replace"):
        line = line.strip()
        if line.startswith("# mouse"):
            idx, name = line[8:].split(":", 1)
            names[int(idx)] = name.strip()
        elif line and line[0].isdigit():
            t, m, dx, dy, btn, fg = line.split(",")
            rows.append((float(t), int(m), int(dx), int(dy), int(btn), int(fg)))
    return names, rows


def pct(v, p):
    return v[min(len(v) - 1, int(p / 100 * len(v)))] if v else 0.0


def describe(path):
    names, rows = load(path)
    print(f"\n== {path}: {len(rows)} reports, {len(names)} mouse(s)")
    out = {}
    for m in sorted(names):
        r = [x for x in rows if x[1] == m]
        if len(r) < 3:
            print(f"  mouse {m} ({names[m]}): {len(r)} reports")
            continue
        gaps = sorted(b[0] - a[0] for a, b in zip(r, r[1:]) if b[0] - a[0] < 50_000)
        if not gaps:
            continue
        moving_us = sum(gaps)
        period = pct(gaps, 50)
        on_grid = sum(1 for g in gaps if abs(g / period - round(g / period)) < 0.25 and g > 0.6 * period)
        fast = sum(1 for g in gaps if g < 0.6 * period)
        mags = sorted(max(abs(x[2]), abs(x[3])) for x in r)
        front = sum(x[5] for x in r) / len(r)
        d = dict(name=names[m], n=len(r), rate=len(gaps) / moving_us * 1e6, period=period,
                 p1=pct(gaps, 1), p10=pct(gaps, 10), p90=pct(gaps, 90), p99=pct(gaps, 99),
                 gmax=gaps[-1], on_grid=on_grid / len(gaps), fast=fast / len(gaps),
                 step_med=pct(mags, 50), step_p99=pct(mags, 99), step_max=mags[-1],
                 zero=sum(1 for x in r if x[2] == 0 and x[3] == 0) / len(r),
                 sx=sum(x[2] for x in r), sy=sum(x[3] for x in r), front=front)
        out[m] = d
        print(f"  mouse {m} ({d['name']}): {d['n']} reports, {d['rate']:.0f} per second while moving"
              f"{'' if front > 0.99 else f'   [window in front only {front:.0%} of the time: not valid]'}")
        print(f"     time between reports, us: 1% {d['p1']:.0f}   10% {d['p10']:.0f}   median {d['period']:.0f}"
              f"   90% {d['p90']:.0f}   99% {d['p99']:.0f}   longest {d['gmax']:.0f}")
        print(f"     on a multiple of the median: {d['on_grid']:.1%}    faster than the median period: {d['fast']:.2%}")
        print(f"     movement per report: median {d['step_med']}   99% {d['step_p99']}   largest {d['step_max']}"
              f"    reports with no movement: {d['zero']:.1%}    total ({d['sx']:+d}, {d['sy']:+d})")
    return out


def strokes(path, pause_us=50_000, show=5):
    """One line per stroke (a run of reports with no pause in it), and how each stroke
    begins and ends: the time since the report before and the movement, report by report."""
    names, rows = load(path)
    m0 = max(names, key=lambda m: sum(1 for x in rows if x[1] == m)) if names else 0
    r = [x for x in rows if x[1] == m0]
    runs, cur = [], []
    for x in r:
        if cur and x[0] - cur[-1][0] > pause_us:
            runs.append(cur)
            cur = []
        cur.append(x)
    if cur:
        runs.append(cur)
    runs = [u for u in runs if len(u) >= 20]
    print(f"\n== {path}: {len(runs)} strokes")
    for i, u in enumerate(runs):
        dur = (u[-1][0] - u[0][0]) / 1000
        zero = sum(1 for x in u if x[2] == 0 and x[3] == 0)
        tail = 0
        for x in reversed(u):
            if x[2] == 0 and x[3] == 0:
                tail += 1
            else:
                break
        def seq(part, first):
            out = []
            for j, x in enumerate(part):
                k = u.index(x)
                gap = "start" if k == 0 else f"{x[0] - u[k - 1][0]:.0f}us"
                out.append(f"{gap}:({x[2]},{x[3]})")
            return "  ".join(out)
        print(f"  stroke {i + 1}: {dur:6.0f} ms, {len(u)} reports ({len(u) / max(dur, 1) * 1000:.0f}/s), "
              f"no-movement {zero} ({zero / len(u):.0%}), ends with {tail} no-movement report(s), "
              f"moved ({sum(x[2] for x in u):+d},{sum(x[3] for x in u):+d})")
        print(f"     begins: {seq(u[:show], True)}")
        print(f"     ends:   {seq(u[-show:], False)}")


if __name__ == "__main__":
    args = sys.argv[1:]
    by_stroke = "--strokes" in args
    for f in [a for a in args if not a.startswith("--")]:
        strokes(f) if by_stroke else describe(f)
