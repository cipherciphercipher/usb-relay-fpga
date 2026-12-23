"""Curve renderer (rtl/curve_render.v): movement spread over time.

Checked: every step ends exactly on its total, takes its stated time, and is spread
evenly in between (never more than one count away from a straight line in time); a
stored curve of many steps takes the sum of their times; stop drops the rest.
The wrapper (sim/tb_curve.v) runs 4 clocks per microsecond.
"""

import random

from unit_sim import Unit

T_US = 4
ST = ("rst", "wr_en", "wr_addr", "wr_data", "play_go", "play_addr", "play_cnt", "stop",
      "imm_valid", "imm_dt", "imm_dx", "imm_dy", "imm_empty")
OUT = ("imm_ready", "mv_valid", "mv_x", "mv_y", "busy", "pos")


def s16(v):
    return v - 65536 if v & 0x8000 else v


class Curve:
    def __init__(self):
        self.u = Unit("tb_curve", ["rtl/curve_render.v", "sim/tb_curve.v"], (), ST, OUT)
        self.u.clock(rst=1)
        self.u.clock(rst=1)

    def clock(self, **kw):
        self.u.clock(**kw)
        if self.u.get("mv_valid"):
            return s16(self.u.get("mv_x")), s16(self.u.get("mv_y"))
        return None

    def run(self, first=None, limit=10_000_000, stop_at=None):
        """Clock until idle.  Returns [(clock, dx, dy)] and the number of clocks."""
        out, n = [], 0
        kw = first or {}
        while True:
            if stop_at is not None and n == stop_at:
                kw = dict(stop=1)
            m = self.clock(**kw)
            kw = {}
            n += 1
            if m:
                out.append((n, m[0], m[1]))
            if not self.u.get("busy") and n > 2:
                return out, n
            assert n < limit

    def imm(self, dt, dx, dy, **kw):
        assert self.u.get("imm_ready")
        return self.run(dict(imm_valid=1, imm_dt=dt, imm_dx=dx & 0xFFFF, imm_dy=dy & 0xFFFF), **kw)

    def write(self, addr, dt, dx, dy):
        self.clock(wr_en=1, wr_addr=addr, wr_data=(dt << 24) | ((dx & 0xFFF) << 12) | (dy & 0xFFF))


def check_even(out, dt, dx, dy, t0=0):
    """Handed-out movement never strays more than a count (and the hand-out delay) from
    the straight line; the step ends on its total."""
    sx = sy = 0
    for n, mx, my in out:
        sx += mx
        sy += my
        f = min(1.0, max(0.0, (n - t0) / (dt * T_US)))
        if n - t0 < dt * T_US:                  # the last piece may be the remainder
            assert abs(sx - dx * f) <= 1.5 + abs(dx) / dt, (n, sx, dx * f)
            assert abs(sy - dy * f) <= 1.5 + abs(dy) / dt, (n, sy, dy * f)
    assert (sx, sy) == (dx, dy)


def test_straight_move_is_even_and_exact():
    c = Curve()
    for dt, dx, dy in ((1000, 100, -37), (500, -7, 250), (3000, 1, 0), (2000, 0, -1),
                       (250, 300, -300), (100000, 9000, -4500)):
        out, n = c.imm(dt, dx, dy)
        assert abs(n - dt * T_US) <= 8, (dt, n)
        check_even(out, dt, dx, dy)


def test_steep_step_still_ends_on_its_total():
    """More counts than the spread can hand out in the time: the rest goes out at the end."""
    c = Curve()
    for dt, dx, dy in ((2, 500, -500), (1, 32767, -32768), (10, -2000, 3)):
        out, n = c.imm(dt, dx, dy)
        assert (sum(o[1] for o in out), sum(o[2] for o in out)) == (dx, dy)
        assert n <= dt * T_US + 8


def test_zero_move_and_zero_time():
    c = Curve()
    out, n = c.imm(100, 0, 0)
    assert out == []
    out, n = c.imm(0, 5, -5)                     # no time given: all at once
    assert (sum(o[1] for o in out), sum(o[2] for o in out)) == (5, -5) and n < 16


def test_stored_curve_takes_the_sum_of_its_steps():
    rng = random.Random(5)
    c = Curve()
    steps = [(rng.randrange(1, 400), rng.randrange(-60, 61), rng.randrange(-60, 61))
             for _ in range(200)]
    steps[3] = (4095, 2047, -2048)                # the largest step that fits
    base = 700
    for i, (dt, dx, dy) in enumerate(steps):
        c.write(base + i, dt, dx, dy)
    c.write(base + len(steps), 100, 999, 999)     # must not be played
    out, n = c.run(dict(play_go=1, play_addr=base, play_cnt=len(steps)))
    total = sum(s[0] for s in steps)
    assert abs(n - total * T_US) <= 12, (n, total * T_US)
    assert sum(o[1] for o in out) == sum(s[1] for s in steps)
    assert sum(o[2] for o in out) == sum(s[2] for s in steps)
    # step by step: the counts come in order, never past a step's total, and each step
    # is complete when its time is up (4 clocks of hand-out delay allowed)
    t = k = 0
    for dt, dx, dy in steps:
        t += dt
        sx = sy = 0
        last = 0
        while (sx, sy) != (dx, dy):
            assert k < len(out)
            sx += out[k][1]
            sy += out[k][2]
            last = out[k][0]
            k += 1
            assert abs(sx) <= abs(dx) and abs(sy) <= abs(dy)
        assert last <= t * T_US + 4, (t, last)
    assert k == len(out)


def test_stop_drops_the_rest_and_a_new_move_starts_clean():
    c = Curve()
    out, n = c.imm(10000, 1000, 1000, stop_at=4000)
    sx = sum(o[1] for o in out)
    assert 90 <= sx <= 110 and n <= 4003          # a tenth of the way, then nothing
    out, n = c.imm(1000, -50, 50)
    check_even(out, 1000, -50, 50)


def test_busy_renderer_does_not_take_a_second_step():
    c = Curve()
    c.clock(imm_valid=1, imm_dt=1000, imm_dx=10, imm_dy=0)
    assert c.u.get("busy") and not c.u.get("imm_ready")
    got = []
    for _ in range(1000 * T_US + 20):
        m = c.clock(imm_valid=1, imm_dt=1000, imm_dx=500, imm_dy=0, play_go=0)
        if m:
            got.append(m[0])
        if not c.u.get("busy"):
            break
    assert sum(got) == 10


def test_a_step_can_end_in_a_report_with_no_movement():
    """A direct step of (0, 0) with imm_empty, and a stored step marked for it, hand out one
    movement of (0, 0) when their time is up.  Without the mark a step of (0, 0) only waits,
    and the mark does nothing to a step that moves."""
    c = Curve()
    out, n = c.run(dict(imm_valid=1, imm_dt=400, imm_dx=0, imm_dy=0, imm_empty=1))
    assert [(x, y) for _, x, y in out] == [(0, 0)]
    assert abs(out[0][0] - 400 * T_US) <= 12
    out, n = c.imm(400, 0, 0)
    assert out == [] and n >= 400 * T_US
    out, n = c.run(dict(imm_valid=1, imm_dt=200, imm_dx=3, imm_dy=0, imm_empty=1))
    assert [(x, y) for _, x, y in out] == [(1, 0)] * 3

    c.write(0, 300, 2, 0)               # a move,
    c.write(1, 375, -2048, 0)           # a step that ends in a report with no movement,
    c.write(2, 500, 0, 0)               # a wait,
    c.write(3, 300, 0, -1)              # and a move
    out, n = c.run(dict(play_go=1, play_addr=0, play_cnt=4))
    assert [(x, y) for _, x, y in out] == [(1, 0), (1, 0), (0, 0), (0, -1)]
    assert abs(out[2][0] - (300 + 375) * T_US) <= 16
    assert abs(out[3][0] - (300 + 375 + 500 + 300) * T_US) <= 16
