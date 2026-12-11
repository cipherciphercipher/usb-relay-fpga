"""Adding input for a full- or low-speed device behind a high-speed hub.

The relay's own link is high speed; the hub talks to the mouse for the host (split
transactions).  The host sends SPLIT + IN twice per poll: a start-split, which nothing
answers, and later a complete-split, which the hub answers with the mouse's report, or
NAK (the mouse had none), or NYET (not ready yet).  The host sends no ACK.

Checked, for a full-speed and a low-speed mouse:
  - movement, wheel and buttons arrive in the mouse's own reports
  - every count arrives exactly once, also when the host does not get a report and asks
    the hub for it again
  - an idle mouse: the relay answers the complete-split in the hub's place, and the
    mouse's own later reports are still accepted (DATA0/DATA1 kept in step), also when
    the host does not get one of the relay's own reports the first time
  - a report the hub hands over in two pieces (MDATA) is left alone, and what was
    waiting goes into a later one
  - a low-speed keyboard: an added key press and release with nothing being typed
"""

import random

import pytest

from bench import MS, US
from usbdev import mouse_report
from usbhub import Node
from test_add_hs import AddPort, unpack, totals
from test_parser import make_keyboard
import test_hub

GAP = 200 * US
KINDS = ["fs", "ls"]


def split_bench(kind, seed, node=None):
    farm = test_hub.Farm()
    b = test_hub.make_bench("hs", farm, seed=seed)
    node = node or farm.mk(kind)
    b.dev.plug(b.root, 1, node)
    b.sim.at(2 * MS, b.dev.plug)
    return b, AddPort(b), node


class Dev:
    """One device behind the hub, as the host and the test see it."""

    def __init__(self, b, node, hd):
        self.b, self.func, self.hd = b, node.func, hd
        self.t = hd.devs[node.func.addr]["target"]

    def poll1(self, ep=1, max_polls=60):
        return (yield from self.b.host.poll(self.t, ep, 1, GAP, max_polls=max_polls))[0]

    def send(self, reports, ep=1):
        for r in reports:
            self.func.queue(ep, r)
        return (yield from self.b.host.poll(self.t, ep, len(reports), GAP))

    def drain(self, ep=1):
        got = []
        while self.func.in_q[ep]:
            got.append((yield from self.poll1(ep)))
            assert len(got) < 2000
        return got

    def quiet(self, ep=1, polls=4):
        """Nothing to send and nothing made: every poll ends in NAK."""
        n = self.b.host.naks
        got = yield from self.b.host.poll(self.t, ep, 1, GAP, max_polls=polls)
        assert got == [] and self.b.host.naks == n + polls, got


def start(b, node, link):
    """Generator: enumerate the hub and the device, read the device's report descriptor
    (that is where the relay takes the report layout from)."""
    hd = yield from test_hub.bring_up(b)
    rec = hd.devs[node.func.addr]
    assert rec["link"] == link and rec["target"].route == "split"
    for i, desc in sorted(node.func.hid_reports.items()):
        rd = yield from b.host.get_descriptor(rec["target"], 0x22, 0, len(desc), recipient=0x81, widx=i)
        assert rd == ("ok", desc)
    return Dev(b, node, hd)


def end(b, add, record, kind, **extra):
    st = add.stat()
    assert b.host.crc_errors == 0
    assert st["lost"] == 0 and not st["moving"], st
    assert b.status()["drop_up"] == 0 and b.status()["drop_down"] == 0
    record(speed="hs", device=kind, reports_changed=st["changed"], **extra)


@pytest.mark.parametrize("kind", KINDS)
def test_nothing_to_add_changes_nothing(kind, record):
    b, add, node = split_bench(kind, 61)
    sent = [mouse_report(i & 7, i, -i, i % 3) for i in range(1, 21)]

    def go():
        d = yield from start(b, node, kind)
        assert (yield from d.send(sent)) == sent
        yield from d.quiet()

    b.run(go(), 900 * MS)
    assert add.stat()["changed"] == 0
    assert node.func.stats["retry"] == 0
    end(b, add, record, kind)


@pytest.mark.parametrize("kind", KINDS)
def test_move_wheel_and_buttons(kind, record):
    b, add, node = split_bench(kind, 62)

    def go():
        d = yield from start(b, node, kind)
        first = [mouse_report(0, 1, 1)] * 3
        assert (yield from d.send(first)) == first               # the length is learned here

        add.move(100, -50)
        yield 50 * US
        got = yield from d.send([mouse_report(0, 3, 4)] * 5)
        assert unpack(got[0]) == (0, 103, -46, 0), unpack(got[0])
        assert got[1:] == [mouse_report(0, 3, 4)] * 4            # taken once, not again

        add.wheel(-2)
        yield 50 * US
        got = yield from d.send([mouse_report(0b10, 0, 0, 1)] * 2)
        assert [unpack(g) for g in got] == [(0b10, 0, 0, -1), (0b10, 0, 0, 1)]

        add.buttons(on=0b00001, off=0b00010)
        yield 50 * US
        got = yield from d.send([mouse_report(0b00110, 1, 1)] * 2)
        assert [unpack(g)[0] for g in got] == [0b00101] * 2
        add.buttons()
        yield 50 * US
        # the release goes out in a report of the relay's own if the mouse has none
        assert unpack((yield from d.poll1()))[0] == 0b00110

        # more than one report can carry
        add.move(20000, 0)
        add.move(20000, 0)
        yield 50 * US
        got = yield from d.send([mouse_report(0b00110, 0, 0)] * 3)
        assert [unpack(g)[1] for g in got] == [16383, 16383, 7234]
        yield from d.send([mouse_report(0b00110, 0, 0)])         # the host moves on: all settled

    b.run(go(), 900 * MS)
    assert node.func.stats["retry"] == 0
    end(b, add, record, kind)


@pytest.mark.parametrize("kind", KINDS)
def test_every_count_arrives_once(kind, record):
    """Movement added at random while the mouse sends, pauses and sends again, and the
    host now and then does not get a packet and asks the hub for it again."""
    b, add, node = split_bench(kind, 63)
    rng = random.Random(7)
    out = {}

    def go():
        d = yield from start(b, node, kind)
        first = [mouse_report(0, 1, 1)] * 2
        assert (yield from d.send(first)) == first
        got, sx, sy, ax, ay = [], 0, 0, 0, 0
        for k in range(60):
            if rng.random() < 0.7:
                x, y = rng.randint(-300, 300), rng.randint(-40, 40)
                add.move(x, y)
                ax += x
                ay += y
            if rng.random() < 0.25:
                d.hd.miss_data = 1                              # the next report is not received
            if rng.random() < 0.6:
                for _ in range(rng.randint(1, 3)):
                    x, y = rng.randint(-20, 20), rng.randint(-20, 20)
                    d.func.queue(1, mouse_report(0, x, y))
                    sx += x
                    sy += y
                got += yield from d.drain()
            else:
                yield 40 * US
                # made by the relay, if anything is still waiting ("moving" also stays
                # set until the host's next poll has shown that the last report got there)
                got += yield from b.host.poll(d.t, 1, 1, GAP, max_polls=3)
        d.hd.miss_data = 0
        got += yield from d.send([mouse_report(0, 0, 0)] * 2)
        x, y, w = totals(got)
        assert (x, y, w) == (sx + ax, sy + ay, 0), ((x, y), (sx + ax, sy + ay))
        out["missed"] = d.hd.stats["missed"]

    b.run(go(), 3000 * MS)
    assert out["missed"] >= 5
    assert node.func.stats["retry"] == 0
    end(b, add, record, kind, host_missed=out["missed"])


@pytest.mark.parametrize("kind", KINDS)
def test_idle_mouse_relay_answers_for_the_hub(kind, record):
    b, add, node = split_bench(kind, 64)
    out = {}

    def go():
        d = yield from start(b, node, kind)
        first = [mouse_report(0b00100, 1, 1), mouse_report(0b00100, 2, 2)]   # middle held
        assert (yield from d.send(first)) == first
        yield from d.quiet()

        add.move(50, -30)
        yield 30 * US
        assert unpack((yield from d.poll1())) == (0b00100, 50, -30, 0)   # buttons as last seen
        add.wheel(3)
        yield 30 * US
        assert unpack((yield from d.poll1())) == (0b00100, 0, 0, 3)
        yield from d.quiet()

        # the mouse's own report after an odd number of made ones
        r = mouse_report(0, 7, -7, 1)
        assert (yield from d.send([r])) == [r]

        # the host does not get a made report the first time: it asks again and gets it
        for k in range(1, 6):
            d.hd.miss_data = 1
            add.move(10 * k, -k)
            yield 30 * US
            assert unpack((yield from d.poll1())) == (0, 10 * k, -k, 0)
            if k % 2:
                r = mouse_report(0, 100, 100)
                assert (yield from d.send([r])) == [r]
        assert d.hd.stats["missed"] == 5

        # a button pressed and released with the mouse idle
        add.buttons(on=0b00001)
        yield 30 * US
        assert unpack((yield from d.poll1())) == (0b00001, 0, 0, 0)
        add.buttons()
        yield 30 * US
        assert unpack((yield from d.poll1())) == (0, 0, 0, 0)
        yield from d.quiet()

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
                d.func.queue(1, r)
            got += yield from d.drain()
            if i % 3 == 1:
                got.append((yield from d.poll1()))
        for i in (1, 4, 7):
            d.func.queue(1, mine[i])
        got += yield from d.drain()
        x, y, _ = totals(got)
        assert (x, y) == (sum(range(1, 9)) + total[0], sum(range(1, 9)) + total[1])
        yield from d.quiet()

    b.run(go(), 2000 * MS)
    assert node.func.stats["retry"] == 0                # the mouse never sent a report twice
    end(b, add, record, kind)


@pytest.mark.parametrize("kind", KINDS)
def test_report_in_two_pieces_is_left_alone(kind, record):
    """Every second report comes back from the hub as MDATA + DATA.  Those pass as they
    are; what is waiting goes into a whole report or one the relay makes."""
    b, add, node = split_bench(kind, 65)
    out = {}

    def go():
        d = yield from start(b, node, kind)
        first = [mouse_report(0, 1, 1)] * 2
        assert (yield from d.send(first)) == first
        b.dev.mdata_every = 2
        got, sx, ax = [], 0, 0
        for k in range(1, 25):
            add.move(k, -1)
            ax += k
            yield 30 * US
            if k % 4:
                d.func.queue(1, mouse_report(0, 2 * k, 5))
                sx += 2 * k
                got += yield from d.drain()
        b.dev.mdata_every = 0
        got += yield from d.send([mouse_report(0, 0, 0)] * 2)
        for _ in range(40):
            if not add.stat()["moving"]:
                break
            got += yield from b.host.poll(d.t, 1, 1, GAP, max_polls=3)
        x, y, _ = totals(got)
        assert x == sx + ax and y == 5 * 18 - 24, (x, y, sx, ax)
        out["pieces"] = b.dev.splits_seen["mdata"]

    b.run(go(), 2000 * MS)
    assert out["pieces"] >= 6
    assert node.func.stats["retry"] == 0
    end(b, add, record, kind, in_pieces=out["pieces"])


def test_low_speed_keyboard_key_press_and_release(record):
    kb = Node(make_keyboard(True, name="kbd-s"), "ls")
    b, add, node = split_bench("ls", 66, node=kb)

    def go():
        d = yield from start(b, node, "ls")
        held = bytes([0x02, 0, 0x09, 0, 0, 0, 0, 0])             # shift + F on the keyboard
        assert (yield from d.send([held] * 2)) == [held] * 2
        add.key(1, 0x1A)                                         # W down
        yield 30 * US
        assert (yield from d.poll1()) == bytes([0x02, 0, 0x09, 0x1A, 0, 0, 0, 0])
        add.key(1, 0xE0)                                         # ctrl down
        yield 30 * US
        d.hd.miss_data = 1                                       # and the host misses it once
        assert (yield from d.poll1()) == bytes([0x03, 0, 0x09, 0x1A, 0, 0, 0, 0])
        add.key(5, 0)                                            # release everything added
        yield 30 * US
        assert (yield from d.poll1()) == held
        yield from d.quiet()
        # the keyboard's own next report, after three made ones
        nxt = bytes([0, 0, 0x04, 0, 0, 0, 0, 0])
        assert (yield from d.send([nxt])) == [nxt]
        add.key(1, 0x04)                                         # A added to a report that passes
        yield 30 * US
        r = bytes([0, 0, 0x05, 0, 0, 0, 0, 0])
        assert (yield from d.send([r])) == [bytes([0, 0, 0x05, 0x04, 0, 0, 0, 0])]

    b.run(go(), 1500 * MS)
    assert b.host.crc_errors == 0 and node.func.stats["retry"] == 0
    record(speed="hs", device="ls keyboard", reports_changed=add.stat()["changed"])
