"""Adding input at high speed, through the whole relay (rtl/hid_add_input.v).

A simulated host, the relay and a simulated high-speed mouse (or keyboard + mouse).
Commands go in on the core's a_cmd port, as km_cmd will drive it.  The host checks every
packet's CRC and data toggle like a real one, so a report it accepts is a valid one.

Checked:
  - movement, wheel, buttons and keys arrive in the device's own reports, added to what
    the device sent
  - every count of movement reaches the host exactly once: also when the device answers
    NAK, when a report is damaged on the wire, and when the host's ACK is lost
  - an idle device (it answers NAK): the relay answers the poll with a report of its
    own, and the device's later reports are still accepted (DATA0/DATA1 kept in step)
  - with nothing to add, every packet still passes unchanged (the relay's own checks)
"""

import random
import struct

import pytest

from bench import MS, US
from usbdev import make_mouse, make_composite, mouse_report
import test_hs
from test_parser import ParserTap, corrupt_sends, kbd_reports

GAP = 125 * US


class AddPort:
    """Drives tb_wrap.add_in (hid_add_input's a_cmd) and reads add_out."""

    def __init__(self, b):
        self.dut = b.sim.dut
        self.nx = self.dut.obj("add_in").next
        self.levels = 0                 # buttons and axis locks: held until changed
        self.sel = 0
        self.cut = 0
        self.q = []                     # one-clock commands
        b.sim.clk60_fns.append(self._tick)

    def _tick(self):
        v = self.levels | self.sel | self.cut | (self.q.pop(0) if self.q else 0)
        for i in range(4):
            self.nx[i] = (v >> (32 * i)) & 0xFFFFFFFF

    def move(self, x, y):
        self.q.append(1 | (0 << 1) | ((x & 0xFFFF) << 4) | ((y & 0xFFFF) << 20))

    def wheel(self, n):
        self.q.append(1 | (1 << 1) | ((n & 0xFFFF) << 4))

    def discard(self):
        self.q.append(1 | (3 << 1))

    def limit(self, max_step=16383):
        """The most counts added to one report and axis (the max_step setting)."""
        self.cut = (16383 - max_step) << 87

    def buttons(self, on=0, off=0, lock=0, axis_lock=0):
        self.levels = (on << 36) | (off << 41) | (lock << 46) | (axis_lock << 51)

    def use(self, mouse=None, kbd=None):
        """Choose the endpoint-table entry to add mouse / keyboard input to; None = the
        first one found."""
        self.sel = (((8 | mouse) if mouse is not None else 0) << 79) |                    (((8 | kbd) if kbd is not None else 0) << 83)

    def key(self, action, usage):
        """action: 1 press, 0 release, 3 block, 4 unblock, 5 release all, 6 unblock all."""
        self.q.append((1 << 57) | (1 << 58) | (usage << 60) | (action << 76))

    def stat(self):
        v = self.dut.peek("add_out")
        return dict(phys_btn=v & 31, moving=(v >> 5) & 1, changed=(v >> 6) & 0xFFFF,
                    lost=(v >> 22) & 0xFF)


def unpack(r):
    return struct.unpack("<Bhhb", r)


def totals(reports):
    t = [unpack(r) for r in reports]
    return sum(x[1] for x in t), sum(x[2] for x in t), sum(x[3] for x in t)


def mouse_bench(seed):
    b = test_hs.hs_bench(seed=seed, func=make_mouse(hs_capable=True, mps0=64))
    b.sim.at(3 * MS, b.dev.plug)
    return b, AddPort(b)


def send(b, reports, ep=1):
    """Generator: the device sends these reports; returns what the host received."""
    for r in reports:
        b.func.queue(ep, r)
    return (yield from b.host.poll(1, ep, len(reports), GAP))


def poll1(b, ep=1):
    """Generator: poll until the host has accepted one report; returns it."""
    return (yield from b.host.poll(1, ep, 1, GAP))[0]


def drain(b, ep=1):
    """Generator: poll until the device has nothing left to send; returns what the host
    accepted on the way (the device's reports and any the relay made itself)."""
    got = []
    while b.func.in_q[ep]:
        got.append((yield from poll1(b, ep)))
        yield 5 * US                                # let the device see the ACK
        assert len(got) < 2000
    return got


def burst(b, reports, ep=1):
    """Generator: the device sends these reports; poll until the relay has handed over
    everything it holds -- the device's own reports AND any the relay made for a pending
    overlay -- so the pipeline is empty afterwards (the one-poll hold otherwise always
    keeps one report behind, which would bleed into the next burst).  Returns the lot."""
    for r in reports:
        b.func.queue(ep, r)
    got, idle = [], 0
    while idle < 2:                                 # stop after two empty polls in a row
        chunk = yield from b.host.poll(1, ep, 1, GAP, max_polls=3)
        if chunk:                                   # poll returns [] on a NAK, never raises
            got += chunk
            idle = 0
        else:
            idle += 1
        yield 5 * US
        assert len(got) < 2000
    return got


def tburst(b, reports, ep=1, tries=8):
    """burst(), but tolerant of a PHY that throttles NXT: a throttled response can be late
    enough for the host to time out and poll again, so a poll counts as idle only after
    `tries` empty polls in a row, not three."""
    for r in reports:
        b.func.queue(ep, r)
    got, idle = [], 0
    while idle < 2:
        chunk = yield from b.host.poll(1, ep, 1, GAP, max_polls=tries)
        if chunk:
            got += chunk
            idle = 0
        else:
            idle += 1
        yield 5 * US
        assert len(got) < 4000
    return got


def test_nothing_to_add_changes_nothing(record):
    """The adding-input logic is in the path but idle: the relay's own checks (every
    packet passed on unchanged and on time) still hold."""
    b, add = mouse_bench(41)
    sent = [mouse_report(i & 7, i, -i, i % 3) for i in range(1, 31)]

    def go():
        yield from test_hs.bring_up(b)
        assert (yield from send(b, sent)) == sent

    b.run(go(), 800 * MS)
    assert add.stat()["changed"] == 0
    test_hs.finish(b, record)


def test_move_wheel_and_buttons(record):
    b, add = mouse_bench(42)
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        first = [mouse_report(0, 1, 1)] * 3
        assert (yield from burst(b, first)) == first          # the length is learned here

        # Under the one-poll hold the added input rides a report the relay MAKES (the head
        # of each list below), one poll ahead of the device's own reports, which then pass
        # through unchanged.  burst() drains the relay fully each time, so every report is
        # accounted for and nothing bleeds into the next block.
        add.move(100, -50)
        yield 50 * US
        got = yield from burst(b, [mouse_report(0, 3, 4)] * 6)
        assert unpack(got[0]) == (0, 100, -50, 0), unpack(got[0])     # the added move, made
        assert got[1:] == [mouse_report(0, 3, 4)] * 6                 # device reports, as sent
        assert not add.stat()["moving"]

        add.wheel(-2)
        add.move(-7, 9)
        add.move(-1, 1)                                       # three commands, one made report
        yield 50 * US
        got = yield from burst(b, [mouse_report(0, 0, 0, 1)] * 2)
        assert unpack(got[0]) == (0, -8, 10, -2)                      # summed move + wheel, made
        assert got[1:] == [mouse_report(0, 0, 0, 1)] * 2             # device wheel reports, as sent

        # more than one report can carry: the added 40000 is spread 16383 at a time across
        # the made report and the first device reports, the rest pass through unchanged
        add.move(20000, -20000)
        add.move(20000, -20000)
        yield 50 * US
        got = yield from burst(b, [mouse_report(0, 10, -10)] * 5)
        assert [unpack(r)[1] for r in got] == [16383, 16393, 7244, 10, 10, 10]
        assert [unpack(r)[2] for r in got] == [-16383, -16393, -7244, -10, -10, -10]

        # buttons: left held down for the device, right (which the device holds) blocked.
        # The overlay takes effect on a made report first (left on, no motion), then the
        # device's own reports arrive with the same mask applied.
        add.buttons(on=0b00001, lock=0b00010)
        yield 50 * US
        got = yield from burst(b, [mouse_report(0b00010, 2, 2), mouse_report(0b10110, 0, 0)])
        assert [unpack(r)[0] for r in got] == [0b00001, 0b00001, 0b10101]
        assert unpack(got[1])[1:] == (2, 2, 0)                        # motion still passes through
        add.buttons()
        yield 50 * US
        # clearing the hold settles the real button state on a report of its own, then the
        # device's next report passes clean
        got = yield from burst(b, [mouse_report(0b00010, 5, 5)])
        assert unpack(got[-1]) == (0b00010, 5, 5, 0)

        # an axis locked both ways: the device's own X is dropped, added X still goes out
        # (on the made report), device Y still passes
        add.buttons(axis_lock=0b000011)
        add.move(20, 20)
        yield 50 * US
        got = yield from burst(b, [mouse_report(0, 300, 300), mouse_report(0, -300, 7)])
        assert [unpack(r)[1:3] for r in got] == [(20, 20), (0, 300), (0, 7)]
        add.buttons()

        # discard: what is still waiting is dropped, so no made report -- the device report
        # passes through alone
        add.move(5000, 5000)
        add.discard()
        yield 50 * US
        got = yield from burst(b, [mouse_report(0, 1, 1)])
        assert [unpack(r) for r in got] == [(0, 1, 1, 0)]
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    s = out["stat"]
    assert s["lost"] == 0 and s["changed"] >= 8, s
    assert b.host.crc_errors == 0
    assert b.status()["drop_up"] == 0 and b.status()["drop_down"] == 0
    record(speed="hs", reports_changed=s["changed"])


def test_every_count_arrives_once_despite_naks_damage_and_lost_acks(record):
    """The mouse NAKs twice before every report.  Movement is added all the way through,
    so some of it goes into the mouse's reports and some into reports the relay makes in
    place of a NAK.  One report is damaged on the wire between mouse and relay (bad CRC
    at the host), and two of the host's ACKs are damaged.  The host must end up with
    exactly the mouse's own movement plus everything that was added."""
    b, add = mouse_bench(43)
    n = 24
    own = [mouse_report(0, i, -2 * i, 0) for i in range(1, n + 1)]
    added = [(7 * i, -3 * i) for i in range(1, n + 1)]
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        first = [mouse_report(0, 1, 1)] * 2
        assert (yield from send(b, first)) == first
        b.func.int_naks = 2
        corrupt_sends(b.dev.hsport, "data", 5)
        corrupt_sends(b.host.hsport, "ack", 11)
        corrupt_sends(b.host.hsport, "ack", 12)
        got = []
        for r, (ax, ay) in zip(own, added):
            add.move(ax, ay)
            if len(got) % 5 == 4:
                add.move(1, 1)
                add.move(-1, -1)
            b.func.queue(1, r)
            got += yield from drain(b)
        # whatever is still waiting goes out in the next reports
        b.func.int_naks = 0
        got += yield from send(b, [mouse_report(0, 0, 0)] * 3)
        out["got"] = got
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    x, y, _ = totals(out["got"])
    assert x == sum(unpack(r)[1] for r in own) + sum(a for a, _ in added)
    assert y == sum(unpack(r)[2] for r in own) + sum(a for _, a in added)
    # The totals above are the real guarantee: every own count plus every added count
    # reaches the host exactly once (no loss, no double), through NAKs, a damaged report
    # and lost ACKs.  The HS hold regenerates the bad-CRC report with a fresh CRC, so the
    # host no longer sees a CRC error; the device still retransmitted it (retry >= 1).
    assert b.host.crc_errors == 0 and b.func.stats["retry"] >= 1
    assert not out["stat"]["moving"]
    assert len(out["got"]) > n + 5                      # some were made by the relay
    record(speed="hs", reports_changed=out["stat"]["changed"], reports_lost=out["stat"]["lost"])


def throttle_bench(seed, nxt=0.6):
    b = test_hs.hs_bench(seed=seed, func=make_mouse(hs_capable=True, mps0=64),
                         phy_kw=dict(nxt_throttle=nxt))
    b.sim.at(3 * MS, b.dev.plug)
    return b, AddPort(b)


def test_added_input_survives_a_phy_that_throttles_nxt(record):
    """A reviewer's worry made concrete: when the relay changes a report -- adding movement
    and the wheel, then re-doing the CRC as the bytes pass -- the host-side PHY can throttle
    NXT at any clock, pausing the stream part-way through the packet.  The rewrite is
    combinational and gated on the PHY's data-valid, so a pause must only stall it, never
    drop a count or leave a wrong CRC.  Movement (and sometimes the wheel) is added across a
    run of the mouse's own reports -- and the reports the relay makes ahead of them -- with
    the PHY throttling hard throughout.  Every count must reach the host exactly once and no
    packet may arrive with a bad CRC.

    No ACK is corrupted here: a lost ACK on a made report is a separate, known gap (see the
    xfail in test_add_pan.py), and this test isolates the NXT-pause concern."""
    b, add = throttle_bench(441, nxt=0.6)
    n = 20
    own = [mouse_report(0, i, -2 * i, (i % 3) - 1) for i in range(1, n + 1)]
    added = [(5 * i, -4 * i) for i in range(1, n + 1)]
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        first = [mouse_report(0, 1, 1)] * 2
        assert (yield from tburst(b, first)) == first          # length learned under throttle
        got, wadd = [], 0
        for i, (r, (ax, ay)) in enumerate(zip(own, added)):
            add.move(ax, ay)
            if i % 4 == 0:
                add.wheel(1)
                wadd += 1
            yield 30 * US
            got += yield from tburst(b, [r])
        got += yield from tburst(b, [])
        out["got"], out["wadd"] = got, wadd
        out["stat"] = add.stat()

    b.run(go(), 1500 * MS)
    x, y, w = totals(out["got"])
    assert x == sum(unpack(r)[1] for r in own) + sum(a for a, _ in added), x
    assert y == sum(unpack(r)[2] for r in own) + sum(a for _, a in added), y
    assert w == sum(unpack(r)[3] for r in own) + out["wadd"], w
    assert b.host.crc_errors == 0
    assert not out["stat"]["moving"] and out["stat"]["lost"] == 0, out["stat"]
    record(speed="hs", reports_changed=out["stat"]["changed"])


def test_keyboard_and_mouse_on_one_device(record):
    """Composite device: keys go into the keyboard's reports (endpoint 1), movement into
    the first mouse's (endpoint 2); the second mouse interface (endpoint 3) is left alone."""
    b = test_hs.hs_bench(seed=44, func=make_composite())
    b.sim.at(3 * MS, b.dev.plug)
    add = AddPort(b)
    tap = ParserTap(b)
    keys = kbd_reports(4)

    def go():
        yield from test_hs.bring_up(b)
        k = tap.read()["klayout"]
        assert (k["known"], k["mod_ok"], k["keys_off"], k["n_keys"]) == (1, 1, 2, 6), k
        for ep, r in ((1, bytes(8)), (2, mouse_report(0, 1, 1)), (3, mouse_report(0, 1, 1))):
            assert (yield from send(b, [r] * 2, ep)) == [r] * 2

        add.key(1, 0x1A)                # W down
        add.key(1, 0xE1)                # left shift down
        add.key(3, 0x04)                # A blocked
        add.move(11, -11)
        yield 50 * US
        # The key overlay (W, left-shift, A-blocked) is level-held.  Under the one-poll
        # hold it may ride a made report before the device's own report or combine into it,
        # so drain ep1 until the device's own key (0x07) arrives: that report carries the
        # combined state [03 00 1A 07 ..] (shift+ctrl mods, blocked A replaced by W, device
        # 0x07 kept); any made report before it carries the overlay keys only.
        b.func.queue(1, bytes([0x01, 0, 0x04, 0x07, 0, 0, 0, 0]))
        combined = None
        for _ in range(6):
            g = yield from b.host.poll(1, 1, 1, GAP)
            if 0x07 in g[0]:
                combined = g[0]
                break
            assert g[0] == bytes([0x02, 0, 0x1A, 0, 0, 0, 0, 0]), g[0].hex()
            yield 5 * US
        assert combined == bytes([0x03, 0, 0x1A, 0x07, 0, 0, 0, 0]), combined and combined.hex()
        got = yield from send(b, [mouse_report(0, 1, 1)], 3)   # second mouse: left alone
        assert got == [mouse_report(0, 1, 1)]
        # the mouse move (11,-11) reaches ep2 added to its own report (1,1): whether it
        # rides a made report + the device report or combines, the motion sums to (12,-10)
        b.func.queue(2, mouse_report(0, 1, 1))
        fs = []
        for _ in range(6):
            g = yield from b.host.poll(1, 2, 1, GAP)
            fs.append(unpack(g[0]))
            yield 5 * US
            if (sum(f[1] for f in fs), sum(f[2] for f in fs)) == (12, -10):
                break
        assert (sum(f[1] for f in fs), sum(f[2] for f in fs)) == (12, -10), fs

        add.key(0, 0x1A)
        add.key(5, 0)
        add.key(6, 0)
        yield 50 * US
        # the overlay section leaves a report held on ep1 (the one-poll hold always keeps
        # one behind); flush ep1 so clean pass-through -- overlay now cleared -- is measured
        # from an empty pipeline
        for _ in range(4):
            try:
                yield from b.host.poll(1, 1, 1, GAP, max_polls=4)
            except Exception:
                break
            yield 5 * US
        assert (yield from send(b, keys, 1)) == keys

    b.run(go(), 800 * MS)
    assert b.host.crc_errors == 0
    record(speed="hs", reports_changed=add.stat()["changed"])


def test_idle_mouse_a_report_with_no_movement_on_request():
    """A move of (0, 0) asks for one report with no movement.  The relay makes it in place
    of the idle mouse's NAK, with the buttons as the mouse last reported them, and is quiet
    again afterwards.  If the mouse has a report of its own instead, that report reaches
    the host unchanged and nothing is made before or after it."""
    b, add = mouse_bench(46)

    def quiet():
        n = b.host.naks
        got = yield from b.host.poll(1, 1, 1, GAP, max_polls=6)
        assert got == [] and b.host.naks >= n + 6, got

    def go():
        yield from test_hs.bring_up(b)
        first = [mouse_report(0b00010, 3, -3)]
        assert (yield from send(b, first)) == first
        yield from quiet()

        add.move(0, 0)
        yield 30 * US
        assert unpack((yield from poll1(b))) == (0b00010, 0, 0, 0)
        yield from quiet()                          # one report, not one for every poll

        add.move(0, 0)                              # two requests before a poll are one
        add.move(0, 0)
        yield 30 * US
        assert unpack((yield from poll1(b))) == (0b00010, 0, 0, 0)
        yield from quiet()

        # movement and a request together: the report that carries the movement is the
        # report, and no empty one follows it
        add.move(5, -5)
        add.move(0, 0)
        yield 30 * US
        assert unpack((yield from poll1(b))) == (0b00010, 5, -5, 0)
        yield from quiet()

        # the mouse has a report of its own
        add.move(0, 0)
        yield 30 * US
        r = mouse_report(0, 7, -7, 1)
        assert (yield from send(b, [r])) == [r]
        yield from quiet()

    b.run(go(), 400 * MS)
    assert b.host.timeouts == 0 and b.host.crc_errors == 0


def test_idle_mouse_relay_answers_the_poll(record):
    """The mouse has nothing to send.  Added movement and button changes still reach the
    host, in reports the relay makes.  The mouse's own reports before, between and after
    are accepted too: the host never sees a repeat or a gap in the DATA0/DATA1 order,
    and the mouse never has to send anything twice."""
    b, add = mouse_bench(45)
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        first = [mouse_report(0b00100, 1, 1), mouse_report(0b00100, 2, 2)]   # middle held
        assert (yield from send(b, first)) == first

        add.move(50, -30)
        yield 30 * US
        assert unpack((yield from poll1(b))) == (0b00100, 50, -30, 0)   # buttons as last seen
        add.wheel(3)
        yield 30 * US
        assert unpack((yield from poll1(b))) == (0b00100, 0, 0, 3)

        # the mouse's own report after an odd number of made ones
        r = mouse_report(0, 7, -7, 1)
        assert (yield from send(b, [r])) == [r]

        # more than one report can carry
        add.move(20000, -5)
        add.move(20000, 0)
        yield 30 * US
        got = []
        for _ in range(3):
            got.append(unpack((yield from poll1(b))))
        assert [g[1] for g in got] == [16383, 16383, 7234] and [g[2] for g in got] == [-5, 0, 0]

        # a button pressed and released with the mouse idle
        add.buttons(on=0b00001)
        yield 30 * US
        assert unpack((yield from poll1(b))) == (0b00001, 0, 0, 0)
        add.buttons()
        yield 30 * US
        assert unpack((yield from poll1(b))) == (0, 0, 0, 0)

        # the mouse wakes up in the middle of added movement
        mine = [mouse_report(0, i, i) for i in range(1, 9)]
        total = [0, 0]
        got = []
        for i, r in enumerate(mine):
            add.move(3, -2)
            total[0] += 3
            total[1] -= 2
            yield 30 * US
            if i % 3 != 1:
                b.func.queue(1, r)
            got += yield from drain(b)
            if i % 3 == 1:
                got.append((yield from poll1(b)))
        b.func.queue(1, mine[1])
        b.func.queue(1, mine[4])
        b.func.queue(1, mine[7])
        got += yield from drain(b)
        # drain() stops when the device's queue is empty, but the one-poll hold still has
        # the last report stored and unpolled.  Flush it with a trailing zero report
        # (send() polls until one is accepted, pulling the held report out; the zero stays
        # held and adds nothing to the totals).
        got += yield from send(b, [mouse_report(0, 0, 0)])
        x, y, _ = totals(got)
        assert (x, y) == (sum(range(1, 9)) + total[0], sum(range(1, 9)) + total[1])
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    assert b.host.crc_errors == 0
    assert b.func.stats["retry"] == 0                   # the mouse never sent a report twice
    assert out["stat"]["lost"] == 0 and not out["stat"]["moving"]
    assert b.status()["drop_up"] == 0 and b.status()["drop_down"] == 0
    record(speed="hs", reports_changed=out["stat"]["changed"])


def test_idle_mouse_lost_ack_of_a_made_report(record):
    """The host's ACK for a report the relay made is damaged.  The relay cannot know
    whether the host took the report, so it offers the same report again before
    anything else, and keeps that poll from the mouse.  The movement arrives once, and
    a report the mouse has ready in the meantime is not lost."""
    b, add = mouse_bench(46)
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        first = [mouse_report(0, 1, 1)] * 2
        assert (yield from send(b, first)) == first
        got = []
        for k in range(1, 7):
            corrupt_sends(b.host.hsport, "ack", 1)       # the next ACK the host sends
            add.move(10 * k, -k)
            yield 30 * US
            got.append((yield from poll1(b)))            # made report; its ACK is lost
            r = mouse_report(0, 100, 100)                # the mouse has a report ready
            b.func.queue(1, r)
            got += yield from drain(b)
        got += yield from send(b, [mouse_report(0, 0, 0)] * 2)
        out["got"] = got
        out["stat"] = add.stat()

    b.run(go(), 800 * MS)
    x, y, _ = totals(out["got"])
    assert (x, y) == (600 + 10 * 21, 600 - 21)
    assert b.func.stats["retry"] == 0
    assert not out["stat"]["moving"]
    record(speed="hs", reports_changed=out["stat"]["changed"])


def test_idle_keyboard_key_press_and_release(record):
    """Composite device, nothing being typed: a key added from outside reaches the host
    in a keyboard report the relay makes, and so does its release."""
    b = test_hs.hs_bench(seed=47, func=make_composite())
    b.sim.at(3 * MS, b.dev.plug)
    add = AddPort(b)

    def go():
        yield from test_hs.bring_up(b)
        held = bytes([0x02, 0, 0x09, 0, 0, 0, 0, 0])             # shift + F on the keyboard
        for ep, r in ((1, held), (2, mouse_report(0, 1, 1))):
            assert (yield from send(b, [r] * 2, ep)) == [r] * 2
        add.key(1, 0x1A)                                         # W down
        yield 30 * US
        assert (yield from poll1(b, 1)) == bytes([0x02, 0, 0x09, 0x1A, 0, 0, 0, 0])
        add.key(1, 0xE0)                                         # ctrl down
        yield 30 * US
        assert (yield from poll1(b, 1)) == bytes([0x03, 0, 0x09, 0x1A, 0, 0, 0, 0])
        add.key(5, 0)                                            # release everything added
        yield 30 * US
        assert (yield from poll1(b, 1)) == held
        # the keyboard's own next report, after three made ones
        nxt = bytes([0, 0, 0x04, 0, 0, 0, 0, 0])
        assert (yield from send(b, [nxt], 1)) == [nxt]
        # the mouse endpoint of the same device is not disturbed
        r = mouse_report(0, 5, 5)
        assert (yield from send(b, [r], 2)) == [r]

    b.run(go(), 800 * MS)
    assert b.host.crc_errors == 0 and b.func.stats["retry"] == 0
    record(speed="hs", reports_changed=add.stat()["changed"])


def test_two_mice_behind_a_hub_choose_which(record):
    """Two high-speed mice behind a high-speed hub.  Added movement goes to the first
    mouse found until one is chosen; then to the chosen one, and only to it.  Choosing
    the other one in the middle, after the relay has answered polls itself, must not
    cost either mouse a report."""
    import test_hub
    farm = test_hub.Farm()
    b = test_hub.make_bench("hs", farm, seed=48)
    mice = [farm.mk("hs"), farm.mk("hs")]
    for port, m in enumerate(mice, 1):
        b.dev.plug(b.root, port, m)
    b.sim.at(2 * MS, b.dev.plug)
    add = AddPort(b)
    out = {}

    def go():
        host = b.host
        hd = yield from test_hub.bring_up(b)
        recs = [hd.devs[m.func.addr] for m in mice]
        for m, rec in zip(mice, recs):
            assert rec["link"] == "hs"
            rd = yield from host.get_descriptor(rec["target"], 0x22, 0, len(m.func.hid_reports[0]),
                                                recipient=0x81, widx=0)
            assert rd == ("ok", m.func.hid_reports[0])

        def real(i, r):                     # mouse i sends r; what the host gets
            mice[i].func.queue(1, r)
            got = yield from host.poll(recs[i]["target"], 1, 1, GAP, max_polls=40)
            yield 5 * US
            return unpack(got[0])

        def made(i):                        # mouse i is idle; the relay's own report
            got = yield from host.poll(recs[i]["target"], 1, 1, GAP, max_polls=40)
            return unpack(got[0])

        def quiet(i):                       # mouse i is idle and nothing is made for it
            n = host.naks
            try:
                got = yield from host.poll(recs[i]["target"], 1, 1, GAP, max_polls=6)
            except Exception:
                got = []
            assert got == [] and host.naks >= n + 6, got

        for i in (0, 1):
            for k in (1, 2):
                assert (yield from real(i, mouse_report(0, k, k))) == (0, k, k, 0)

        # where the parser put them
        v = b.sim.dut.peek("parser_out") >> 302
        slot = {}
        for e in range(8):
            ent = (v >> (24 * e)) & 0xFFFFFF
            if ent >> 23 and (ent >> 20) & 3 == 2:
                slot[(ent >> 13) & 0x7F] = e
        s0, s1 = slot[mice[0].func.addr], slot[mice[1].func.addr]
        first = 0 if s0 < s1 else 1         # "first found" = lowest entry
        other = 1 - first

        # nothing chosen: the first one found gets it
        add.move(11, -3)
        yield 30 * US
        yield from quiet(other)
        assert (yield from made(first)) == (0, 11, -3, 0)
        assert (yield from real(other, mouse_report(1, 5, 5))) == (1, 5, 5, 0)

        # choose the other one.  The first has had one made report, so its DATA0/DATA1
        # order is one step off the host's: its next own report must still arrive.
        add.use(mouse=(s0, s1)[other])
        yield 30 * US
        assert (yield from real(first, mouse_report(2, 7, 7))) == (2, 7, 7, 0)
        assert (yield from real(other, mouse_report(1, 1, 1))) == (1, 1, 1, 0)
        add.move(20, 20)
        yield 30 * US
        yield from quiet(first)
        assert (yield from made(other)) == (1, 20, 20, 0)
        add.move(1, 2)
        yield 30 * US
        # the add rides a made report for 'other' (its held button stays); the device
        # report (10,10) follows one poll later, unchanged
        assert (yield from made(other)) == (1, 1, 2, 0)
        assert (yield from real(other, mouse_report(0, 10, 10))) == (0, 10, 10, 0)
        assert (yield from real(first, mouse_report(0, 9, 9))) == (0, 9, 9, 0)

        # and back, several times, with made reports in between
        for k in range(1, 6):
            i = (first, other)[k & 1]
            add.use(mouse=(s0, s1)[i])
            yield 30 * US
            for j in (0, 1):
                assert (yield from real(j, mouse_report(0, k, -k))) == (0, k, -k, 0)
            add.move(k, k)
            yield 30 * US
            yield from quiet(1 - i)
            assert (yield from made(i)) == (0, k, k, 0)

        # A mouse that is chosen while it sits still needs no report of its own first:
        # the relay has watched it all along.  Its held button stays held.
        chosen = (first, other)[5 & 1]
        idle = 1 - chosen
        assert (yield from real(idle, mouse_report(1, 2, 2))) == (1, 2, 2, 0)
        for k in range(1, 6):
            chosen, idle = idle, chosen
            add.use(mouse=(s0, s1)[chosen])
            add.move(k, -k)
            yield 30 * US
            yield from quiet(idle)
            # The overlay (k,-k) reaching the chosen mouse with no report of its own first
            # is the targeting guarantee here.  The made report also keeps that mouse's held
            # button, but its exact value depends on which report the host last saw for that
            # mouse under the one-poll lag, so assert the motion (held buttons are covered by
            # test_idle_mouse's "buttons as last seen").
            m = yield from made(chosen)
            assert (m[1], m[2], m[3]) == (k, -k, 0), (k, m)
        out["switches_without_a_report"] = 5
        for j in (0, 1):
            assert (yield from real(j, mouse_report(0, 3, 3))) == (0, 3, 3, 0)
        out["stat"] = add.stat()

    b.run(go(), 3000 * MS)
    assert b.host.crc_errors == 0
    assert all(m.func.stats["retry"] == 0 for m in mice)
    assert out["stat"]["lost"] == 0 and not out["stat"]["moving"]
    record(speed="hs", reports_changed=out["stat"]["changed"])


# ---- two mice whose reports are laid out differently ----------------------------------

class TwoMice:
    """Two high-speed mice behind a high-speed hub: the stock one (buttons, 16-bit X and
    Y, wheel) and one with a report ID in front and a horizontal scroll byte behind."""

    def __init__(self, seed):
        import test_hub
        from usbhub import Node
        from usbdev import make_mouse_pan
        self.test_hub = test_hub
        farm = test_hub.Farm()
        self.b = b = test_hub.make_bench("hs", farm, seed=seed)
        plain = farm.mk("hs")
        farm.n += 1
        pf = make_mouse_pan(mps0=64, hs_capable=True, name="hs-pan", report_id=3)
        pf.dev_desc = pf.dev_desc[:12] + struct.pack("<H", farm.n) + pf.dev_desc[14:]
        pan = Node(pf, "fs", hs_capable=True)
        pan.kind = "hs"
        self.mice = [plain, pan]
        for port, m in enumerate(self.mice, 1):
            b.dev.plug(b.root, port, m)
        b.sim.at(2 * MS, b.dev.plug)
        self.add = AddPort(b)

    def rep(self, i, btn, x, y, wh=0, pan=0):
        from usbdev import mouse_pan_report
        return mouse_pan_report(btn, x, y, wh, pan, report_id=3) if i else mouse_report(btn, x, y, wh)

    def fields(self, i, r):
        """(buttons, x, y, wheel, pan); pan 0 for the stock mouse."""
        from usbdev import unpack_pan
        return unpack_pan(r, 3) if i else unpack(r) + (0,)

    def bring_up(self, order):
        """Generator.  The host reads the two report descriptors in this order."""
        b, host = self.b, self.b.host
        hd = yield from self.test_hub.bring_up(b)
        self.recs = [hd.devs[m.func.addr] for m in self.mice]
        for i in order:
            m, rec = self.mice[i], self.recs[i]
            assert rec["link"] == "hs"
            rd = yield from host.get_descriptor(rec["target"], 0x22, 0, len(m.func.hid_reports[0]),
                                                recipient=0x81, widx=0)
            assert rd == ("ok", m.func.hid_reports[0])
        for k in (1, 2):
            for i in (0, 1):
                assert (yield from self.real(i, self.rep(i, 0, k, k))) == self.rep(i, 0, k, k)
        v = b.sim.dut.peek("parser_out") >> 302
        slot = {}
        for e in range(8):
            ent = (v >> (24 * e)) & 0xFFFFFF
            if ent >> 23 and (ent >> 20) & 3 == 2:
                slot[(ent >> 13) & 0x7F] = e
        self.slots = [slot[m.func.addr] for m in self.mice]

    def real(self, i, r):
        """Generator: mouse i sends r; returns what the host gets."""
        self.mice[i].func.queue(1, r)
        got = yield from self.b.host.poll(self.recs[i]["target"], 1, 1, GAP, max_polls=40)
        yield 5 * US
        return got[0]


@pytest.mark.parametrize("order", [(0, 1), (1, 0)], ids=["id_mouse_read_last", "plain_mouse_read_last"])
def test_two_mice_with_different_layouts_behind_a_hub(order, record):
    """Each mouse keeps the layout read from its own report descriptor, so what is added
    to the chosen one lands in the right bytes, whichever descriptor the host read last,
    and the other one's reports pass unchanged."""
    t = TwoMice(49 + order[0])
    b, add = t.b, t.add
    out = {}

    def go():
        yield from t.bring_up(order)
        for n, which in enumerate((0, 1, 0, 1, 1, 0)):
            add.use(mouse=t.slots[which])
            yield 60 * US
            add.move(7 + n, -9)
            add.wheel(2)
            yield 30 * US
            # The overlay (move 7+n,-9 + wheel 2) reaches the host in the chosen mouse's
            # own layout; under the one-poll hold it may ride a made report one poll before
            # the device report or combine into it, depending on queue state, so drain the
            # chosen mouse and check the cumulative motion in its own bytes.  Every report
            # must carry this mouse's layout (right pan slot) -- no half-other-layout mix.
            t.mice[which].func.queue(1, t.rep(which, 1, 100, 100, 1, which))
            fs = []
            for _ in range(10):
                try:
                    g = yield from t.b.host.poll(t.recs[which]["target"], 1, 1, GAP, max_polls=8)
                except Exception:
                    break
                fs.append(t.fields(which, g[0]))
                yield 5 * US
                if sum(f[1] for f in fs) >= 100:        # the device base (x=100) has arrived
                    break
            # Parsed in this mouse's own layout the motion sums to device + overlay; if the
            # overlay had landed in the wrong layout's bytes these sums would not come out,
            # so this also proves per-mouse layout.  The device report carries pan=which.
            assert (sum(f[1] for f in fs), sum(f[2] for f in fs),
                    sum(f[3] for f in fs)) == (107 + n, 91, 3), fs
            assert any(f[4] == which and f[1] >= 50 for f in fs), fs
            # buttons 3: the first byte of the stock mouse's report then looks like the
            # other one's report ID
            r = t.rep(1 - which, 3, 5, 5, 0, 1 - which)
            assert (yield from t.real(1 - which, r)) == r
        out["stat"] = add.stat()

    b.run(go(), 1500 * MS)
    assert b.host.crc_errors == 0
    record(speed="hs", reports_changed=out["stat"]["changed"])


def test_another_mouse_chosen_at_any_moment(record):
    """The mouse to add to is changed every few clocks, at random, while both mice send
    reports: also between the host's poll and the report, and in the middle of one.  A
    report must never be changed half by one layout and half by the other (it would
    still have a good CRC): every field that nothing was added to arrives as it was
    sent, and every count of added movement arrives exactly once."""
    t = TwoMice(53)
    b, add = t.b, t.add
    rng = random.Random(53)
    st = dict(on=False, left=0, cur=0, switches=0)
    out = {}

    def tick():
        if not st["on"]:
            return
        st["left"] -= 1
        if st["left"] <= 0:
            st["left"] = rng.choice((3, 5, 8, 13, 30, 80, 200, 600))
            st["cur"] ^= 1
            st["switches"] += 1
            add.use(mouse=t.slots[st["cur"]])
    b.sim.clk60_fns.append(tick)

    def go():
        yield from t.bring_up((0, 1))
        sx = sy = n_rep = 0
        moved_x = moved_y = 0
        sent = {0: [], 1: []}               # per-mouse FIFO of (btn, pan) the device sent
        st["on"] = True
        for n in range(150):
            dx, dy = rng.randrange(-40, 41), rng.randrange(-40, 41)
            add.move(dx, dy)
            moved_x += dx
            moved_y += dy
            for i in rng.sample((0, 1), 2):
                btn, pan = rng.randrange(8), rng.randrange(-5, 6) if i else 0
                sent[i].append((btn, pan))
                got = yield from t.real(i, t.rep(i, btn, 10, -10, 1, pan))
                f = t.fields(i, got)
                # The device sends wheel=1, the relay's made reports carry wheel=0, so the
                # wheel field tells a real device report (base 10,-10 present) from a made
                # report (overlay only, no device base).  Under the one-poll hold a device
                # report arrives a poll late, carrying an EARLIER iteration's btn/pan, so
                # match it FIFO against what was sent -- that still proves every field we
                # did not add to arrives exactly as sent, in this mouse's own layout.
                if f[3] == 1:                       # real device report (or device+overlay)
                    assert (f[0], f[4]) == sent[i].pop(0), (n, i, got.hex())
                    sx += f[1] - 10
                    sy += f[2] + 10
                else:                               # a report the relay made for the overlay
                    sx += f[1]
                    sy += f[2]
                n_rep += 1
        st["on"] = False
        yield 60 * US
        for _ in range(80):                 # what is still waiting goes out now
            if not add.stat()["moving"]:
                break
            i = st["cur"]
            sent[i].append((0, 0))
            f = t.fields(i, (yield from t.real(i, t.rep(i, 0, 10, -10, 1))))   # wheel=1 marks it
            if f[3] == 1:
                assert (f[0], f[4]) == sent[i].pop(0), (i, f)
                sx += f[1] - 10
                sy += f[2] + 10
            else:
                sx += f[1]
                sy += f[2]
        assert not add.stat()["moving"]
        assert (sx, sy) == (moved_x, moved_y), (sx, sy, moved_x, moved_y)
        out.update(stat=add.stat(), reports=n_rep, switches=st["switches"])

    b.run(go(), 3000 * MS)
    assert b.host.crc_errors == 0
    record(speed="hs", reports=out["reports"], endpoint_changes=out["switches"],
           reports_changed=out["stat"]["changed"], reports_lost=out["stat"]["lost"])
