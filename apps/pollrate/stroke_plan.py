"""Make a replay plan from one stroke of a wire recording (app0 record ... CSV).

    python stroke_plan.py recording.csv OUT_PREFIX [--stroke N] [--max-steps 2000]

Every report of the stroke becomes one step of a stored curve with its original time
since the report before, in microseconds: a report with movement as a move, a report with
no movement as a step that ends in an empty report.  Writes

    OUT_PREFIX.plan.txt    lines "ms,command" for the sender: the km.curve writes, then km.play
    OUT_PREFIX.want.csv    the stroke itself, for the comparison (t_us from its first report)
"""

import sys


def load(path):
    rows = []
    for line in open(path):
        f = line.strip().split(",")
        if f[0].isdigit():
            rows.append((int(f[0]), int(f[4]), int(f[5])))
    return rows


def strokes(rows, pause_us=50_000):
    cur = []
    for r in rows:
        if cur and r[0] - cur[-1][0] > pause_us:
            yield cur
            cur = []
        cur.append(r)
    if cur:
        yield cur


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    opt = dict(zip(sys.argv[1:], sys.argv[2:]))
    src, prefix = args[0], args[1]
    max_steps = int(opt.get("--max-steps", 2000))
    cands = [s for s in strokes(load(src)) if 200 <= len(s) <= max_steps]
    if not cands:
        sys.exit("no stroke of 200 to %d reports in the recording" % max_steps)
    s = cands[int(opt.get("--stroke", 1)) - 1]
    t0 = s[0][0]
    steps, last = [], t0 - 1000
    for t, dx, dy in s:
        dt = t - last
        while dt > 4095:                    # a step holds at most 4095 us: wait in pieces
            steps.append((4000, 0, 0, 0))
            dt -= 4000
        steps.append((max(dt, 1), dx, dy, 1 if dx == 0 and dy == 0 else 0))
        last = t
    if len(steps) > 2048:
        sys.exit("the stroke needs %d steps; the curve memory holds 2048" % len(steps))
    with open(prefix + ".plan.txt", "w") as f:
        for i, (dt, dx, dy, empty) in enumerate(steps):
            cmd = f"km.curve({i},{dt},0,0,1)" if empty else f"km.curve({i},{dt},{dx},{dy})"
            f.write(f"{100 + i // 4},{cmd}\n")
        f.write(f"{100 + len(steps) // 4 + 400},km.play(0,{len(steps)})\n")
    with open(prefix + ".want.csv", "w") as f:
        for t, dx, dy in s:
            f.write(f"{t - t0},{dx},{dy}\n")
    empty = sum(1 for x in s if x[1] == 0 and x[2] == 0)
    print(f"stroke of {len(s)} reports over {(s[-1][0] - t0) / 1000:.0f} ms, {empty} with no movement, "
          f"{len(steps)} steps; play starts at {100 + len(steps) // 4 + 400} ms")


if __name__ == "__main__":
    main()
