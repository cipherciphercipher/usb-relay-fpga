"""Adding horizontal scroll, through the whole relay.

A mouse that has a horizontal scroll byte (Consumer page, AC Pan) says so in its report
descriptor; the relay reads where the byte is.  Up to 127 counts are added per report.

Checked on all three kinds of link:
  - high speed: scroll added to the mouse's own reports, a large amount spread over several
    reports, a report made for an idle mouse, every count once with NAKs, a damaged report
    and lost ACKs, a mouse with a report ID
  - full and low speed behind a high-speed hub, and plugged straight in: the same
  - a mouse without the byte: the command does nothing and nothing is left waiting; the
    same for a wheel command to a mouse without a wheel

The field is 8 bits.  If the mouse scrolls sideways itself in the same report and the sum
does not fit, the sum stops at +-127 (high speed, and behind a hub) or wraps (plugged
straight in at full or low speed, see rtl/fsls_add.v), as it does for an 8-bit wheel.  The
tests that count every unit therefore keep the mouse's own value at 0 while a lot is added.
"""

import random

import pytest

from bench import Bench, MS, US
from usbdev import (make_mouse, make_mouse_pan, mouse_report, mouse_pan_report as rpt,
                    unpack_pan, device_desc, config_desc, hid_interface, UsbFunction)
from usbhub import Node
from test_add_hs import AddPort, GAP as HS_GAP, unpack, burst, drain
from test_parser import ParserTap, corrupt_sends
import test_add_split as sp
import test_fsls
import test_hs


def pan(add, n):
    add.q.append(1 | (2 << 1) | ((n & 0xFFFF) << 4))


def totals(reports, rid=0):
    t = [unpack_pan(r, rid) for r in reports]
    return tuple(sum(x[i] for x in t) for i in (1, 2, 3, 4))


def sdrain(d, reports):
    """Split burst: queue reports, poll until the relay hands over everything (device
    reports + any made for a pending overlay); stop after two empty polls in a row."""
    for r in reports:
        d.func.queue(1, r)
    got, idle = [], 0
    while idle < 2:
        chunk = yield from d.b.host.poll(d.t, 1, 1, sp.GAP, max_polls=3)
        if chunk:
            got += chunk
            idle = 0
        else:
            idle += 1
        yield 5 * US
        assert len(got) < 2000
    return got


# ------------------------------------------------------------------------ high speed

def hs_bench(seed, rid=0, func=None):
    func = func or make_mouse_pan(hs_capable=True, mps0=64, report_id=rid)
    b = test_hs.hs_bench(seed=seed, func=func)
    b.sim.at(3 * MS, b.dev.plug)
    return b, AddPort(b)


def hs_send(b, reports):
    for r in reports:
        b.func.queue(1, r)
    return (yield from b.host.poll(1, 1, len(reports), HS_GAP))


def hs_poll1(b):
    return (yield from b.host.poll(1, 1, 1, HS_GAP))[0]


def hs_quiet(b, polls=4):
    n = b.host.naks
    got = yield from b.host.poll(1, 1, 1, HS_GAP, max_polls=polls)
    assert got == [] and b.host.naks == n + polls, got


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


@pytest.mark.parametrize("rid", [0, 6])
def test_high_speed_scroll_added_and_made(rid, record):
    b, add = hs_bench(401 + rid, rid)
    tap = ParserTap(b)
    out = {}
    R = lambda *a: rpt(*a, report_id=rid)
    U = lambda r: unpack_pan(r, rid)

    def go():
        yield from test_hs.bring_up(b)
        assert tap.read()["pan"] == dict(ok=1, off=6 + (1 if rid else 0))
        first = [R(0, 1, 1)] * 3
        assert (yield from burst(b, first)) == first

        # Under the one-poll hold the added scroll rides a report the relay MAKES (buttons
        # as last seen, everything else 0 + the overlay), one poll before the mouse's own
        # reports, which then pass through unchanged.  burst() drains the relay fully.
        pan(add, 5)
        yield 50 * US
        got = yield from burst(b, [R(2, 3, 4, -1, 1)] * 3)
        assert U(got[0]) == (0, 0, 0, 0, 5), U(got[0])          # the scroll, made
        assert got[1:] == [R(2, 3, 4, -1, 1)] * 3               # device reports, unchanged

        # with movement and the wheel added in the same made report, each in its own field
        add.move(100, -50)
        add.wheel(2)
        pan(add, -3)
        yield 50 * US
        got = yield from burst(b, [R(0, 1, 1, 1, 1)] * 2)
        assert U(got[0]) == (2, 100, -50, 2, -3), U(got[0])     # buttons as last seen
        assert got[1:] == [R(0, 1, 1, 1, 1)] * 2

        # more than one report can carry: 127 a time, and the mouse's own value stays in.
        # cumulative scroll 127+125+44-2-2 == 300 added + (-2)*4 the mouse sent
        pan(add, 300)
        yield 50 * US
        got = yield from burst(b, [R(0, 0, 0, 0, -2)] * 4)
        assert [U(g)[4] for g in got] == [127, 125, 44, -2, -2], [U(g) for g in got]

        # a lock on the wheel does not hold horizontal scroll back (made report + devices)
        add.buttons(axis_lock=0b110000)
        pan(add, 4)
        yield 50 * US
        got = yield from burst(b, [R(0, 0, 0, 5, 5)] * 2)
        assert [U(g)[3:] for g in got] == [(0, 4), (0, 5), (0, 5)]
        add.buttons()
        yield 50 * US
        assert (yield from burst(b, [])) == []                  # clearing the lock makes none

        # idle mouse: the relay makes the report, buttons as last seen, the rest zero
        assert (yield from burst(b, [R(4, 0, 0, 0, 9)])) == [R(4, 0, 0, 0, 9)]
        pan(add, -130)
        yield 50 * US
        got = yield from burst(b, [])
        assert [U(g) for g in got] == [(4, 0, 0, 0, -127), (4, 0, 0, 0, -3)]
        own = [R(0, i, -i, 1, i) for i in range(1, 6)]
        assert (yield from burst(b, own)) == own                # nothing added: unchanged
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    s = out["stat"]
    assert s["lost"] == 0 and not s["moving"], s
    assert b.host.crc_errors == 0 and b.func.stats["retry"] == 0
    assert b.status()["drop_up"] == 0 and b.status()["drop_down"] == 0
    record(speed="hs", report_id=rid, reports_changed=s["changed"])


def test_high_speed_every_count_once_despite_naks_damage_and_lost_acks(record):
    b, add = hs_bench(403)
    n = 24
    rng = random.Random(403)
    own = [rpt(0, i, -i) for i in range(1, n + 1)]
    added = [rng.randint(-200, 200) for _ in range(n)]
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
        for r, a in zip(own, added):
            pan(add, a)
            add.move(a, -a)
            b.func.queue(1, r)
            got += yield from hs_drain(b)
        b.func.int_naks = 0
        got += yield from hs_send(b, [rpt(0, 0, 0)] * 4)
        got += yield from burst(b, [])
        out["got"] = got
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    x, y, w, p = totals(out["got"])
    sx, sy, _, spn = totals(own)
    want = (sx + sum(added), sy - sum(added), 0, spn + sum(added))
    assert (x, y, w, p) == want, ((x, y, w, p), "want", want)    # every count exactly once
    assert not out["stat"]["moving"] and b.host.crc_errors == 0
    record(speed="hs", reports_changed=out["stat"]["changed"], reports_lost=out["stat"]["lost"])


def no_wheel_mouse():
    """Three buttons, 8-bit X and Y, nothing else."""
    desc = bytes([0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00,
                  0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01,
                  0x81, 0x02, 0x95, 0x01, 0x75, 0x05, 0x81, 0x01,
                  0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x02,
                  0x81, 0x06, 0xC0, 0xC0])
    dd = device_desc(mps0=64, pid=0x0005)
    cd = config_desc([hid_interface(0, 0x81, len(desc), 2, mps=8, interval=1)])
    f = UsbFunction("plain", dd, cd, ("Sim", "Sim Plain Mouse"), {0: desc},
                    qualifier=__import__("struct").pack("<BBHBBBBBB", 10, 6, 0x0200, 0, 0, 0, 64, 1, 0))
    f.add_in_ep(1)
    return f


def test_a_field_the_mouse_does_not_have_leaves_nothing_waiting(record):
    """Scroll sent to a mouse with no horizontal scroll byte, and wheel sent to a mouse
    with no wheel: nothing is changed, no report is made, and "something is waiting" does
    not stay set (a script waiting for it to clear would wait for ever)."""
    seen = {}
    for name, func in (("no_pan", make_mouse(hs_capable=True, mps0=64)), ("no_wheel", no_wheel_mouse())):
        b, add = hs_bench(404, func=func)
        tap = ParserTap(b)
        own = mouse_report(0, 3, 4, 1) if name == "no_pan" else bytes([0, 3, 4])

        def go():
            yield from test_hs.bring_up(b)
            assert tap.read()["pan"]["ok"] == 0
            assert (yield from burst(b, [own] * 2)) == [own] * 2
            pan(add, 5)
            if name == "no_wheel":
                add.wheel(3)
            yield 50 * US
            assert not add.stat()["moving"]                      # nothing is left waiting
            assert (yield from b.host.poll(1, 1, 1, HS_GAP, max_polls=4)) == []   # no report made
            assert (yield from burst(b, [own] * 2)) == [own] * 2
            # what the mouse does have still works: the added move rides a made report, the
            # mouse's own report follows unchanged, and nothing leaked into the missing field
            add.move(7, -7)
            yield 50 * US
            got = yield from burst(b, [own])
            if name == "no_pan":
                assert [unpack(g) for g in got] == [(0, 7, -7, 0), (0, 3, 4, 1)], [g.hex() for g in got]
            else:
                assert got == [bytes([0, 7, 0xF9]), own], [g.hex() for g in got]
            seen[name] = add.stat()

        b.run(go(), 800 * MS)
        assert seen[name]["lost"] == 0 and not seen[name]["moving"]
        assert b.host.crc_errors == 0
    record(speed="hs", cases=len(seen))


# ------------------------------------------------ behind a high-speed hub (split)

@pytest.mark.parametrize("kind", ["fs", "ls"])
def test_behind_a_hub_scroll_idle_and_every_count_once(kind, record):
    node = Node(make_mouse_pan(kind == "ls", name="pan-" + kind), kind)
    b, add, node = sp.split_bench(kind, 411, node=node)
    rng = random.Random(41)
    out = {}

    def go():
        d = yield from sp.start(b, node, kind)
        first = [rpt(4, 1, 1)] * 3
        assert (yield from sdrain(d, first)) == first

        # the added scroll (and wheel) ride a report the relay makes, one poll before the
        # mouse's own reports, which then pass through unchanged (sdrain drains fully)
        pan(add, 5)
        add.wheel(-1)
        yield 50 * US
        got = yield from sdrain(d, [rpt(4, 2, 2, 1, 1)] * 3)
        assert unpack_pan(got[0]) == (4, 0, 0, -1, 5), got[0].hex()   # made, buttons as last seen
        assert got[1:] == [rpt(4, 2, 2, 1, 1)] * 3

        pan(add, -130)
        yield 30 * US
        got = yield from sdrain(d, [])
        assert [unpack_pan(g) for g in got] == [(4, 0, 0, 0, -127), (4, 0, 0, 0, -3)]
        r = rpt(0, 7, -7, 1, 1)
        assert (yield from sdrain(d, [r])) == [r]

        got, ap = [], 0
        for k in range(40):
            if rng.random() < 0.7:
                a = rng.randint(-200, 200)
                pan(add, a)
                ap += a
            if rng.random() < 0.25:
                d.hd.miss_data = 1
            if rng.random() < 0.6:
                for _ in range(rng.randint(1, 3)):
                    d.func.queue(1, rpt(0, 1, 1, rng.randint(-2, 2)))
                got += yield from d.drain()
            else:
                yield 40 * US
                got += yield from b.host.poll(d.t, 1, 1, sp.GAP, max_polls=3)
        d.hd.miss_data = 0
        got += yield from sdrain(d, [rpt(0, 0, 0)] * 4)
        assert totals(got)[3] == ap, (totals(got), ap)
        out["missed"] = d.hd.stats["missed"]

    b.run(go(), 3000 * MS)
    assert out["missed"] >= 3
    assert node.func.stats["retry"] == 0
    sp.end(b, add, record, kind, host_missed=out["missed"])


# ------------------------------------------------ full and low speed, plugged straight in

def fsls_send(b, reports):
    for r in reports:
        b.func.queue(1, r)
    return (yield from b.host.poll(1, 1, len(reports), test_fsls.interval(b)))


@pytest.mark.parametrize("speed", test_fsls.SPEEDS)
def test_straight_in_scroll_idle_and_every_count_once(speed, record):
    ls = speed == "ls"
    b = Bench(low_speed=ls, seed=421, func=make_mouse_pan(low_speed=ls), host_kw=dict(timeout_bits=16))
    b.sim.at(3 * MS, b.dev.plug)
    add = AddPort(b)
    rng = b.rng
    sent, got = [], []
    added = [0]
    n = 10 if ls else 30

    def one_poll(tries=4):
        return (yield from b.host.poll(1, 1, 1, test_fsls.interval(b), max_polls=tries))

    def go():
        yield from test_fsls.bring_up(b)
        first = [rpt(4, 1, 1)] * 2
        assert (yield from fsls_send(b, first)) == first

        pan(add, 5)
        add.move(100, -50)
        add.wheel(2)
        yield 50 * US
        g = yield from fsls_send(b, [rpt(4, 3, 4, -1, 1)] * 2)
        assert [unpack_pan(x) for x in g] == [(4, 103, -46, 1, 6), (4, 3, 4, -1, 1)]

        # values that make stuffed bits come and go in the last byte of the report
        for own, a in [(-1, 1), (0, -1), (0x7E, 1), (63, 64), (-64, -63), (0, 127), (0, -127)]:
            pan(add, a)
            yield 50 * US
            g = yield from fsls_send(b, [rpt(7, -1, -1, -1, own)])
            assert unpack_pan(g[0]) == (7, -1, -1, -1, max(-127, min(127, own + a))), (own, a)

        assert (yield from one_poll()) == []                     # nothing to add: NAK
        pan(add, -130)
        yield 50 * US
        assert [unpack_pan(x) for x in (yield from one_poll())] == [(7, 0, 0, 0, -127)]
        assert [unpack_pan(x) for x in (yield from one_poll())] == [(7, 0, 0, 0, -3)]
        assert (yield from one_poll()) == []                     # once only

        for _ in range(n):
            a = rng.randint(-150, 150)
            added[0] += a
            pan(add, a)
            yield 50 * US
            if rng.random() < 0.7:
                r = rpt(0, rng.randint(-6, 6), rng.randint(-6, 6), rng.randint(-2, 2))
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
    x, y, w, p = totals(got)
    sx, sy, sw, spn = totals(sent)
    assert (x, y, w, p) == (sx, sy, sw, spn + added[0])
    assert b.host.timeouts == 0
    record(speed=speed, reports=len(sent), bad_packets=b.host.crc_errors,
           device_missed_acks=b.dev.missed_acks)


# ------------------------------------------------ limits, locks, report ID, odd timing

def refused_xy_mouse():
    """8 buttons, X and Y 10 bits each (a layout that is not handled), an 8-bit wheel."""
    desc = bytes([0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,
                  0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00, 0x25, 0x01, 0x95, 0x08, 0x75, 0x01,
                  0x81, 0x02,
                  0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x16, 0x01, 0xFE, 0x26, 0xFF, 0x01, 0x75, 0x0A,
                  0x95, 0x02, 0x81, 0x06,
                  0x75, 0x04, 0x95, 0x01, 0x81, 0x03,
                  0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
                  0xC0])
    import struct
    dd = device_desc(mps0=64, pid=0x0006)
    cd = config_desc([hid_interface(0, 0x81, len(desc), 2, mps=8, interval=1)])
    f = UsbFunction("ten-bit", dd, cd, ("Sim", "Sim 10-bit Mouse"), {0: desc},
                    qualifier=struct.pack("<BBHBBBBBB", 10, 6, 0x0200, 0, 0, 0, 64, 1, 0))
    f.add_in_ep(1)
    return f


def test_movement_for_a_layout_that_is_not_handled_leaves_nothing_waiting(record):
    """X and Y in a form the relay does not change: movement sent to it is not left
    waiting and no report is made for it; the wheel, which is understood, still works."""
    b, add = hs_bench(405, func=refused_xy_mouse())
    tap = ParserTap(b)
    own = bytes([0x01, 0x34, 0x12, 0x05, 0x02])
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        m = tap.read()["layout"]
        assert (m["known"], m["unsup"], m["x_w"], m["y_w"], m["wh_off"], m["wh_w"]) == (1, 1, 0, 0, 4, 8), m
        assert (yield from burst(b, [own] * 2)) == [own] * 2
        add.move(5, 5)
        yield 50 * US
        assert not add.stat()["moving"]                          # X/Y not handled: nothing waits
        assert (yield from b.host.poll(1, 1, 1, HS_GAP, max_polls=4)) == []   # no report made
        assert (yield from burst(b, [own] * 2)) == [own] * 2
        # the wheel is understood: the added count rides a report the relay makes (buttons
        # kept, X/Y/wheel zeroed + the overlay), the mouse's own reports pass unchanged
        add.wheel(2)
        yield 50 * US
        got = yield from burst(b, [own] * 2)
        assert got == [bytes([0x01, 0, 0, 0, 0x02]), own, own], [g.hex() for g in got]
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    assert out["stat"]["lost"] == 0 and not out["stat"]["moving"]
    assert b.host.crc_errors == 0
    record(speed="hs")


def test_high_speed_limit_per_report_discard_and_a_large_amount(record):
    b, add = hs_bench(406)
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        first = [rpt(0, 1, 1)] * 2
        assert (yield from burst(b, first)) == first
        # the max_step setting: above 127 it changes nothing for an 8-bit field.  burst()
        # drains the made report and the devices, so each spread ends in a trailing zero;
        # the sum still equals the amount added.
        for lim, amount, want in ((200, 300, [127, 127, 46]), (50, 120, [50, 50, 20]),
                                  (30, -100, [-30, -30, -30, -10])):
            add.limit(lim)
            yield 20 * US
            pan(add, amount)
            yield 50 * US
            g = yield from burst(b, [rpt(0, 0, 0)] * (len(want) + 1))
            vals = [unpack_pan(r)[4] for r in g]
            # the clamped spread, then however many trailing zeros burst drained; sum kept
            assert [v for v in vals if v] == want and sum(vals) == amount, (lim, vals)

        add.limit()
        yield 20 * US

        # "discard what is waiting" covers scroll
        pan(add, 300)
        yield 50 * US
        assert add.stat()["moving"]
        add.discard()
        yield 50 * US
        assert not add.stat()["moving"]
        own = [rpt(0, 2, 2, 1, 3)] * 2
        assert (yield from burst(b, own)) == own                 # nothing waiting: unchanged

        # a very large amount sent at once keeps its direction
        for _ in range(17):
            pan(add, 32767)
        yield 50 * US
        got = yield from hs_send(b, [rpt(0, 0, 0)] * 3)
        assert [unpack_pan(r)[4] for r in got] == [127, 127, 127]
        add.discard()
        yield 50 * US
        # after discarding a large backlog a settle report of the relay's own may lead,
        # then the mouse's own reports pass unchanged
        g = yield from burst(b, own)
        assert g[-2:] == own and all(unpack_pan(x) == (0, 0, 0, 0, 0) for x in g[:-2]), [x.hex() for x in g]
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    assert out["stat"]["lost"] == 0 and not out["stat"]["moving"]
    assert b.host.crc_errors == 0
    record(speed="hs", limits_checked=3)


@pytest.mark.parametrize("speed", test_fsls.SPEEDS)
def test_straight_in_wheel_sent_while_the_mouse_is_being_set_up(speed, record):
    """A wheel count sent before the host has read the report descriptor.  The descriptor
    arrives in 8-byte packets, and for a moment the relay knows X and Y but not yet the
    wheel: the count must be kept, not thrown away."""
    ls = speed == "ls"
    b = Bench(low_speed=ls, seed=422)
    b.sim.at(3 * MS, b.dev.plug)
    add = AddPort(b)

    def go():
        host = b.host
        sp_ = yield from host.wait_connect()
        host.open_port(sp_)
        b.taps(sp_ == "ls")
        yield from host.reset()
        yield 200 * US
        add.wheel(3)
        yield 50 * US
        info = yield from host.enumerate(1)
        test_fsls.check_info(info, b.func)
        got = yield from fsls_send_stock(b, [mouse_report(0, 1, 1)] * 3)
        assert sum(unpack(g)[3] for g in got) == 3, [unpack(g) for g in got]
        assert [unpack(g)[:3] for g in got] == [(0, 1, 1)] * 3

    b.run(go(), 900 * MS)
    assert b.host.timeouts == 0 and b.host.crc_errors == 0
    assert not add.stat()["moving"]
    record(speed=speed)


def fsls_send_stock(b, reports):
    for r in reports:
        b.func.queue(1, r)
    return (yield from b.host.poll(1, 1, len(reports), test_fsls.interval(b)))


@pytest.mark.parametrize("speed", test_fsls.SPEEDS)
def test_straight_in_wheel_lock_report_id_and_many_stuffed_bits_lost(speed, record):
    ls = speed == "ls"
    rid = 6
    b = Bench(low_speed=ls, seed=423, func=make_mouse_pan(low_speed=ls, report_id=rid),
              host_kw=dict(timeout_bits=16))
    b.sim.at(3 * MS, b.dev.plug)
    add = AddPort(b)
    R = lambda *a: rpt(*a, report_id=rid)
    U = lambda r: unpack_pan(r, rid)
    out = {}

    def one_poll(tries=4):
        return (yield from b.host.poll(1, 1, 1, test_fsls.interval(b), max_polls=tries))

    def go():
        yield from test_fsls.bring_up(b)
        first = [R(4, 1, 1)] * 2
        assert (yield from fsls_send(b, first)) == first

        # report ID: every field one byte later
        pan(add, 5)
        add.move(100, -50)
        yield 50 * US
        other = bytes([rid + 1, 1, 2, 3, 4, 5, 6, 7])
        got = yield from fsls_send(b, [other, R(4, 3, 4, -1, 1), R(4, 3, 4, -1, 1)])
        assert got[0] == other
        assert [U(g) for g in got[1:]] == [(4, 103, -46, -1, 6), (4, 3, 4, -1, 1)]
        pan(add, -3)
        yield 50 * US
        assert [U(g) for g in (yield from one_poll())] == [(4, 0, 0, 0, -3)]   # made, with the ID

        # the wheel locked both ways: its own value is dropped, scroll is not held back
        add.buttons(axis_lock=0b110000)
        pan(add, 4)
        yield 50 * US
        got = yield from fsls_send(b, [R(0, 0, 0, 5, 5)] * 2)
        assert [U(g)[3:] for g in got] == [(0, 9), (0, 5)]
        add.buttons()
        yield 50 * US
        out["bad_before"] = b.host.crc_errors

        # Every field of the mouse's report is -1 (one long run of ones, a stuffed bit
        # after every six) and +1 is added to each: the changed report has no stuffed bits
        # at all, so it is shorter than the relay's head start allows for.  The host may
        # get one packet it rejects; the mouse sends it again and nothing is lost or doubled.
        add.move(1, 1)
        add.wheel(1)
        pan(add, 1)
        yield 50 * US
        got = yield from fsls_send(b, [R(0, -1, -1, -1, -1)])
        got += yield from fsls_send(b, [R(0, 0, 0)] * 2)
        got += yield from one_poll()
        t = [U(g) for g in got]
        assert tuple(sum(x[i] for x in t) for i in (1, 2, 3, 4)) == (0, 0, 0, 0), t

    b.run(go(), 1500 * MS)
    assert b.host.timeouts == 0
    assert out["bad_before"] == 0
    assert b.host.crc_errors <= 1
    assert not add.stat()["moving"]
    record(speed=speed, report_id=rid, bad_packets=b.host.crc_errors,
           device_missed_acks=b.dev.missed_acks)
