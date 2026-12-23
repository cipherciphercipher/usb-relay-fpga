"""Adding input to a mouse whose X and Y are 12 bits each, packed into three bytes,
through the whole relay.

X is one byte and the low half of the next; Y is the high half of that byte and the byte
after it.  The relay reads that layout from the mouse's report descriptor.  Up to 1023
counts are added per report and axis.

Checked on all three kinds of link:
  - high speed (rtl/hid_add_input.v): movement, wheel and buttons; a large move spread
    over several reports; every count once with NAKs, a damaged report and lost ACKs; a
    mouse with a report ID, and a report with another ID left alone
  - full and low speed behind a high-speed hub (split transactions): the same, with the
    host not getting packets and asking again, and a report made for an idle mouse
  - full and low speed plugged straight in (rtl/fsls_add.v): the same, with values that
    make stuffed bits come and go
"""

import random

import pytest

from bench import Bench, MS, US
from usbdev import make_mouse12, mouse12_report as rpt, unpack12
from usbhub import Node
from test_add_hs import AddPort, GAP as HS_GAP, burst as hs_burst
from test_parser import ParserTap, corrupt_sends
import test_add_split as sp
import test_fsls
import test_hs

KINDS = ["fs", "ls"]


def totals(reports, rid=0):
    t = [unpack12(r, rid) for r in reports]
    return sum(x[1] for x in t), sum(x[2] for x in t), sum(x[3] for x in t)


# ------------------------------------------------------------------------ high speed

def hs_bench(seed, rid=0):
    b = test_hs.hs_bench(seed=seed, func=make_mouse12(hs_capable=True, mps0=64, report_id=rid))
    b.sim.at(3 * MS, b.dev.plug)
    return b, AddPort(b)


def hs_send(b, reports):
    for r in reports:
        b.func.queue(1, r)
    return (yield from b.host.poll(1, 1, len(reports), HS_GAP))


def hs_poll1(b):
    return (yield from b.host.poll(1, 1, 1, HS_GAP))[0]


def hs_drain(b):
    """Poll until the mouse has nothing left to send.  A few polls at a time: after a lost
    ACK the mouse only has a report to repeat, which the host throws away, and then there
    may be nothing new to wait for."""
    got = []
    for _ in range(2000):
        if not b.func.in_q[1]:
            return got
        got += yield from b.host.poll(1, 1, 1, HS_GAP, max_polls=6)
        yield 5 * US
    raise AssertionError("the mouse's reports never got through")


def test_high_speed_move_wheel_and_buttons(record):
    b, add = hs_bench(301)
    tap = ParserTap(b)
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        m = tap.read()["layout"]
        assert (m["known"], m["x_off"], m["x_w"], m["y_off"], m["y_w"]) == (1, 1, 12, 2, 12), m
        first = [rpt(0, 1, 1)] * 3
        assert (yield from hs_burst(b, first)) == first          # the length is learned here

        # Under the one-poll hold the added input rides a report the relay MAKES (got[0]),
        # one poll ahead of the device's own reports, which then pass through unchanged.
        # hs_burst drains the relay fully each time, so nothing bleeds into the next block.
        add.move(100, -50)
        yield 50 * US
        got = yield from hs_burst(b, [rpt(0x80, 3, 4, -1)] * 4)
        assert unpack12(got[0]) == (0, 100, -50, 0), unpack12(got[0])     # the added move, made
        assert got[1:] == [rpt(0x80, 3, 4, -1)] * 4                       # device reports, as sent

        # the added move lands on the made report in this mouse's 12-bit layout; the device's
        # own reports pass through unchanged one poll later.  The made report keeps the last
        # buttons the host saw (0x80 from the block above, then 1 from these reports).
        prev_btn = 0x80
        for (dx, dy), (ax, ay) in [((255, 15), (1, 1)), ((-1, -1), (1, 1)), ((0, 0), (-1, -1)),
                                   ((0x0FF, -256), (0x301, 255)), ((1000, -1000), (1023, -1023))]:
            add.move(ax, ay)
            yield 50 * US
            got = yield from hs_burst(b, [rpt(1, dx, dy, 5)] * 2)
            assert unpack12(got[0]) == (prev_btn, ax, ay, 0), ((dx, dy), (ax, ay), got[0].hex())
            assert got[1:] == [rpt(1, dx, dy, 5)] * 2
            prev_btn = 1

        # more than one report can carry: 1023 a time.  The made report carries the first
        # 1023; the next 1023s ride the device reports until the add is spent (5000 total),
        # then the device reports pass through unchanged.
        add.move(5000, -5000)
        yield 50 * US
        got = yield from hs_burst(b, [rpt(0, 2, -2)] * 6)
        assert [unpack12(r)[1] for r in got] == [1023, 1025, 1025, 1025, 910, 2, 2]
        assert [unpack12(r)[2] for r in got] == [-1023, -1025, -1025, -1025, -910, -2, -2]

        # wheel and buttons: left held down for the device, right (which the device holds)
        # blocked.  The overlay takes effect on a made report first (the pending wheel), then
        # the device's own reports arrive with the button mask applied.
        add.wheel(-2)
        add.buttons(on=0b00001, lock=0b00010)
        yield 50 * US
        got = yield from hs_burst(b, [rpt(0b00010, 2, 2, 1), rpt(0b10110, 0, 0)])
        assert [unpack12(r) for r in got] == [(0b00001, 0, 0, -2), (0b00001, 2, 2, 1),
                                              (0b10101, 0, 0, 0)]
        add.buttons()
        yield 50 * US
        # clearing the hold settles the real button state on a report of its own, then the
        # device's next report passes clean
        got = yield from hs_burst(b, [rpt(0b00010, 5, 5)])
        assert [unpack12(r) for r in got] == [(0b10110, 0, 0, 0), (0b00010, 5, 5, 0)]

        # an axis locked both ways: the device's own X is dropped, added X still goes out
        # (on the made report), device Y still passes
        add.buttons(axis_lock=0b000011)
        add.move(20, 20)
        yield 50 * US
        got = yield from hs_burst(b, [rpt(0, 300, 300), rpt(0, -300, 7)])
        assert [unpack12(r)[1:3] for r in got] == [(20, 20), (0, 300), (0, 7)]
        add.buttons()
        yield 50 * US
        got = yield from hs_burst(b, [rpt(0, 1, 1)])
        assert [unpack12(r) for r in got] == [(0, 1, 1, 0)]
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    s = out["stat"]
    assert s["lost"] == 0 and not s["moving"], s
    assert b.host.crc_errors == 0
    assert b.status()["drop_up"] == 0 and b.status()["drop_down"] == 0
    record(speed="hs", reports_changed=s["changed"])


def test_high_speed_every_count_once_despite_naks_damage_and_lost_acks(record):
    """As in test_add_hs: the mouse NAKs twice before every report, so some of what is
    added goes into reports the relay makes itself; one report is damaged on the wire and
    two of the host's ACKs are lost."""
    b, add = hs_bench(302)
    n = 24
    own = [rpt(0, i, -2 * i) for i in range(1, n + 1)]
    added = [(37 * i, -53 * i) for i in range(1, n + 1)]       # up to 888 and -1272 a step
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        first = [rpt(0, 1, 1)] * 2
        assert (yield from hs_send(b, first)) == first
        b.func.int_naks = 2
        corrupt_sends(b.dev.hsport, "data", 5)
        corrupt_sends(b.host.hsport, "ack", 11)
        corrupt_sends(b.host.hsport, "ack", 12)
        got = []
        for r, (ax, ay) in zip(own, added):
            add.move(ax, ay)
            b.func.queue(1, r)
            got += yield from hs_drain(b)
        b.func.int_naks = 0
        got += yield from hs_send(b, [rpt(0, 0, 0)] * 4)
        out["got"] = got
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    x, y, _ = totals(out["got"])
    assert x == sum(unpack12(r)[1] for r in own) + sum(a for a, _ in added)
    assert y == sum(unpack12(r)[2] for r in own) + sum(a for _, a in added)
    # The HS hold regenerates the bad-CRC report with a fresh CRC, so the host no longer
    # sees a CRC error; the device still retransmitted it (retry >= 1).
    assert b.host.crc_errors == 0 and b.func.stats["retry"] >= 1
    assert not out["stat"]["moving"]
    assert len(out["got"]) > n + 5                              # some were made by the relay
    record(speed="hs", reports_changed=out["stat"]["changed"], reports_lost=out["stat"]["lost"])


def test_high_speed_report_id_and_idle_mouse(record):
    """The same mouse with a report ID: every offset is one byte later.  A report with
    another ID on the same endpoint passes as it is, and what was waiting goes into the
    next report that is the mouse's.  An idle mouse gets a report made for it."""
    rid = 3
    b, add = hs_bench(303, rid)
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        first = [rpt(4, 1, 1, 0, rid)] * 3                       # middle button held
        assert (yield from hs_burst(b, first)) == first

        # Under the one-poll hold the overlay rides a report the relay MAKES, in this mouse's
        # own layout (report ID kept, buttons as last seen), one poll ahead of the device's
        # own reports.  The report with another ID passes unchanged; the mouse's own reports
        # pass unchanged one poll later.
        add.move(-700, 900)
        yield 50 * US
        other = bytes([rid + 4, 0x11, 0x22, 0x33, 0x44, 0x55])
        got = yield from hs_burst(b, [other, rpt(4, 5, 5, 0, rid), rpt(4, 5, 5, 0, rid)])
        assert unpack12(got[0], rid) == (4, -700, 900, 0), got[0].hex()   # the added move, made
        assert got[1] == other                                           # another ID: left alone
        assert got[2:] == [rpt(4, 5, 5, 0, rid)] * 2                      # device reports, as sent

        # idle: the relay answers the polls itself, with the last real buttons; each added
        # move comes out on a made report
        add.move(1023, -1023)
        add.move(77, -1)
        yield 50 * US
        got = yield from hs_burst(b, [])
        assert [unpack12(r, rid) for r in got] == [(4, 1023, -1023, 0), (4, 77, -1, 0)]
        # and the mouse's own reports are still accepted afterwards
        own = [rpt(0, i, -i, 1, rid) for i in range(1, 6)]
        assert (yield from hs_burst(b, own)) == own
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    assert out["stat"]["lost"] == 0 and not out["stat"]["moving"]
    assert b.host.crc_errors == 0 and b.func.stats["retry"] == 0
    record(speed="hs", reports_changed=out["stat"]["changed"])


# ------------------------------------------------ behind a high-speed hub (split)

def split_start(kind, seed):
    node = Node(make_mouse12(kind == "ls", name="p12-" + kind), kind)
    return sp.split_bench(kind, seed, node=node)


@pytest.mark.parametrize("kind", KINDS)
def test_behind_a_hub_move_idle_and_every_count_once(kind, record):
    b, add, node = split_start(kind, 311)
    rng = random.Random(12)
    out = {}

    def go():
        d = yield from sp.start(b, node, kind)

        def sburst(reports):
            """Queue these reports, then poll until the relay has handed over everything it
            holds -- the device's own reports and any it made for a pending overlay -- so the
            pipeline is empty afterwards (the one-poll hold otherwise keeps one behind)."""
            for rr in reports:
                d.func.queue(1, rr)
            got, idle = [], 0
            while idle < 2:                             # stop after two empty polls in a row
                chunk = yield from b.host.poll(d.t, 1, 1, sp.GAP, max_polls=3)
                if chunk:
                    got += chunk
                    idle = 0
                else:
                    idle += 1
                yield 5 * US
                assert len(got) < 2000
            return got

        first = [rpt(4, 1, 1)] * 3
        assert (yield from sburst(first)) == first

        # Under the one-poll hold the overlay rides a report the relay MAKES, one poll ahead
        # of the device's own reports, which then pass through unchanged.
        add.move(100, -50)
        yield 50 * US
        got = yield from sburst([rpt(4, 255, 15)] * 3)
        assert unpack12(got[0]) == (4, 100, -50, 0), got[0].hex()    # the added move, made
        assert got[1:] == [rpt(4, 255, 15)] * 3                      # device reports, as sent

        # idle mouse: the relay answers for the hub itself, with the last real buttons
        add.move(-1023, 600)
        yield 30 * US
        got = yield from sburst([])
        assert [unpack12(r) for r in got] == [(4, -1023, 600, 0)]
        r = rpt(0, 7, -7, 1)
        assert (yield from sburst([r])) == [r]

        # random: the mouse sends, pauses, the host now and then does not get a packet.  The
        # overlay may ride a made report ahead of the device report or combine into it; either
        # way the cumulative motion is device + added, every count exactly once.
        got, sx, sy, ax, ay = [], 0, 0, 0, 0
        for k in range(40):
            if rng.random() < 0.7:
                x, y = rng.randint(-1500, 1500), rng.randint(-300, 300)
                add.move(x, y)
                ax += x
                ay += y
            if rng.random() < 0.25:
                d.hd.miss_data = 1
            if rng.random() < 0.6:
                for _ in range(rng.randint(1, 3)):
                    x, y = rng.randint(-200, 200), rng.randint(-20, 20)
                    d.func.queue(1, rpt(0, x, y))
                    sx += x
                    sy += y
                got += yield from d.drain()
            else:
                yield 40 * US
                got += yield from b.host.poll(d.t, 1, 1, sp.GAP, max_polls=3)
        d.hd.miss_data = 0
        got += yield from sburst([rpt(0, 0, 0)] * 4)
        x, y, w = totals(got)
        assert (x, y, w) == (sx + ax, sy + ay, 0), ((x, y), (sx + ax, sy + ay))
        assert not add.stat()["moving"]
        out["missed"] = d.hd.stats["missed"]

    b.run(go(), 3000 * MS)
    assert out["missed"] >= 3
    assert node.func.stats["retry"] == 0
    sp.end(b, add, record, kind, host_missed=out["missed"])


# ------------------------------------------------ full and low speed, plugged straight in

def fsls_bench(speed, seed, **kw):
    ls = speed == "ls"
    b = Bench(low_speed=ls, seed=seed, func=make_mouse12(low_speed=ls), **kw)
    b.sim.at(3 * MS, b.dev.plug)
    return b, AddPort(b)


def fsls_send(b, reports):
    for r in reports:
        b.func.queue(1, r)
    return (yield from b.host.poll(1, 1, len(reports), test_fsls.interval(b)))


# values whose sums are long runs of ones or zeros: stuffed bits appear and disappear
STUFF = [(-1, -1, 0, 0), (0, 0, -1, -1), (255, 15, 1, 1), (-1, -1, 1, 1), (63, 127, 1, 1),
         (0x7E0, 0x0FF, 0x01F, -0x100), (-300, 255, 299, -256), (1000, -1000, 1023, -1023),
         (0, 0, 1023, -1023), (0x555, -0x556, 0x2AA, -0x2AA)]


@pytest.mark.parametrize("speed", test_fsls.SPEEDS)
def test_straight_in_move_and_bit_stuffing(speed, record):
    b, add = fsls_bench(speed, 321)

    def go():
        yield from test_fsls.bring_up(b)
        first = [rpt(0, 1, 1)] * 2
        assert (yield from fsls_send(b, first)) == first

        add.move(100, -50)
        yield 50 * US
        got = yield from fsls_send(b, [rpt(0x80, 3, 4, -1)] * 3)
        assert unpack12(got[0]) == (0x80, 103, -46, -1), got[0].hex()
        assert got[1:] == [rpt(0x80, 3, 4, -1)] * 2

        s12 = lambda v: ((v + 0x800) & 0xFFF) - 0x800
        for px, py, ax, ay in STUFF:
            add.move(ax, ay)
            yield 50 * US
            got = yield from fsls_send(b, [rpt(7, px, py, -1)])
            assert unpack12(got[0]) == (7, s12(px + ax), s12(py + ay), -1), (px, py, ax, ay, got[0].hex())

        add.wheel(3)
        add.buttons(on=2)
        yield 50 * US
        got = yield from fsls_send(b, [rpt(1, 5, 5)] * 2)
        assert [unpack12(g) for g in got] == [(3, 5, 5, 3), (3, 5, 5, 0)]
        add.buttons()

    b.run(go(), 900 * MS)
    assert b.host.timeouts == 0 and b.host.crc_errors == 0
    assert not b.phy_errors(), b.phy_errors()[:3]
    assert not b.contention(), b.contention()[:3]
    record(speed=speed, cases=len(STUFF), device_missed_acks=b.dev.missed_acks)


@pytest.mark.parametrize("speed", test_fsls.SPEEDS)
def test_straight_in_idle_mouse_and_every_count_once(speed, record):
    b, add = fsls_bench(speed, 322, host_kw=dict(timeout_bits=16))
    rng = b.rng
    sent, got = [], []
    added = [0, 0]
    n = 10 if speed == "ls" else 30

    def one_poll(tries=4):
        return (yield from b.host.poll(1, 1, 1, test_fsls.interval(b), max_polls=tries))

    def go():
        yield from test_fsls.bring_up(b)
        first = [rpt(4, 1, 1)] * 2
        assert (yield from fsls_send(b, first)) == first
        assert (yield from one_poll()) == []                     # nothing to add: NAK

        # idle: the relay makes the report, with the last real buttons
        for ax, ay in [(100, -50), (-1, -1), (1023, -1023)]:
            add.move(ax, ay)
            yield 50 * US
            assert [unpack12(g) for g in (yield from one_poll())] == [(4, ax, ay, 0)]
            assert (yield from one_poll()) == []                 # once only

        for _ in range(n):
            ax, ay = rng.randint(-900, 900), rng.randint(-9, 9)
            added[0] += ax
            added[1] += ay
            add.move(ax, ay)
            yield 50 * US
            if rng.random() < 0.7:
                r = rpt(0, rng.randint(-600, 600), rng.randint(-6, 6))
                sent.append(r)
                got.extend((yield from fsls_send(b, [r])))
            else:
                got.extend((yield from one_poll()))
        for _ in range(6):
            sent.append(rpt(0, 0, 0))
            got.extend((yield from fsls_send(b, [rpt(0, 0, 0)])))
        got.extend((yield from one_poll()))

    b.run(go(), 1500 * MS)
    assert not add.stat()["moving"]
    x, y, _ = totals(got)
    sx, sy, _ = totals(sent)
    assert (x, y) == (sx + added[0], sy + added[1])
    assert b.host.timeouts == 0
    record(speed=speed, reports=len(sent), bad_packets=b.host.crc_errors,
           device_missed_acks=b.dev.missed_acks)


# ------------------------------------------------ the limit per report, locks, report ID

def test_high_speed_limit_per_report(record):
    """The max_step setting with 12-bit fields: a limit above what the field can take
    still means 1023, a smaller one is used as it is."""
    b, add = hs_bench(304)
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        first = [rpt(0, 1, 1)] * 2
        assert (yield from hs_send(b, first)) == first
        add.limit(1024)
        yield 20 * US
        add.move(5000, -5000)
        yield 50 * US
        got = yield from hs_send(b, [rpt(0, 0, 0)] * 6)
        assert [unpack12(r)[1] for r in got] == [1023, 1023, 1023, 1023, 908, 0]
        assert [unpack12(r)[2] for r in got] == [-1023, -1023, -1023, -1023, -908, 0]
        for lim, amount, want in ((200, 500, [200, 200, 100, 0]), (30, 100, [30, 30, 30, 10, 0])):
            add.limit(lim)
            yield 20 * US
            add.move(amount, -amount)
            yield 50 * US
            got = yield from hs_send(b, [rpt(0, 0, 0)] * len(want))
            assert [unpack12(r)[1] for r in got] == want, (lim, [unpack12(r) for r in got])
            assert [unpack12(r)[2] for r in got] == [-w for w in want]
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    assert out["stat"]["lost"] == 0 and not out["stat"]["moving"]
    assert b.host.crc_errors == 0
    record(speed="hs", limits_checked=3)


@pytest.mark.parametrize("speed", test_fsls.SPEEDS)
def test_straight_in_axis_locks_and_report_id(speed, record):
    """Plugged straight in: an axis locked both ways (the mouse's own value is dropped,
    what is added still goes out), for X and for Y, whose field starts in the middle of a
    byte; then the same mouse with a report ID, every field one byte later."""
    b, add = fsls_bench(speed, 323)

    def go():
        yield from test_fsls.bring_up(b)
        first = [rpt(0, 1, 1)] * 2
        assert (yield from fsls_send(b, first)) == first
        for lock, want in ((0b001100, [(320, 20), (-300, 0)]), (0b000011, [(20, 320), (0, 7)])):
            add.buttons(axis_lock=lock)
            add.move(20, 20)
            yield 50 * US
            got = yield from fsls_send(b, [rpt(0, 300, 300), rpt(0, -300, 7)])
            assert [unpack12(g)[1:3] for g in got] == want, (lock, [unpack12(g) for g in got])
            add.buttons()
            yield 50 * US
        own = [rpt(0, 5, -5)] * 2
        assert (yield from fsls_send(b, own)) == own             # the locks are off again

    b.run(go(), 900 * MS)
    assert b.host.timeouts == 0 and b.host.crc_errors == 0

    rid = 3
    ls = speed == "ls"
    b2 = Bench(low_speed=ls, seed=324, func=make_mouse12(low_speed=ls, report_id=rid))
    b2.sim.at(3 * MS, b2.dev.plug)
    add2 = AddPort(b2)

    def go2():
        yield from test_fsls.bring_up(b2)
        first = [rpt(4, 1, 1, 0, rid)] * 2
        assert (yield from fsls_send(b2, first)) == first
        add2.move(100, -50)
        yield 50 * US
        other = bytes([rid + 4, 0x11, 0x22, 0x33, 0x44, 0x55])
        got = yield from fsls_send(b2, [other, rpt(4, 255, 15, 0, rid), rpt(4, 255, 15, 0, rid)])
        assert got[0] == other                                   # another report: left alone
        assert unpack12(got[1], rid) == (4, 355, -35, 0), got[1].hex()
        assert got[2] == rpt(4, 255, 15, 0, rid)
        # idle: the made report starts with the ID
        add2.move(-1023, 600)
        yield 50 * US
        got = yield from b2.host.poll(1, 1, 1, test_fsls.interval(b2), max_polls=4)
        assert [unpack12(g, rid) for g in got] == [(4, -1023, 600, 0)]

    b2.run(go2(), 900 * MS)
    assert b2.host.timeouts == 0 and b2.host.crc_errors == 0
    assert not add2.stat()["moving"]
    record(speed=speed, report_id=rid)
