"""Adding mouse input at full and low speed, the device plugged straight into the relay
(rtl/fsls_add.v), through the whole relay.

The simulated host checks every packet's CRC, bit stuffing and data toggle, so a report
it accepts is a valid one.
"""

import pytest

from bench import Bench, MS, US
from usbdev import mouse_report
from test_add_hs import AddPort, unpack
from test_fsls import bring_up, interval, SPEEDS
from test_parser import corrupt_sends


def bench(speed, seed, **kw):
    b = Bench(low_speed=speed == "ls", seed=seed, **kw)
    b.sim.at(3 * MS, b.dev.plug)
    return b, AddPort(b)


def send(b, reports):
    for r in reports:
        b.func.queue(1, r)
    return (yield from b.host.poll(1, 1, len(reports), interval(b)))


@pytest.mark.parametrize("speed", SPEEDS)
def test_move_wheel_and_buttons(speed, record):
    b, add = bench(speed, 201)

    def go():
        yield from bring_up(b)
        first = [mouse_report(0, 1, 1)] * 2
        assert (yield from send(b, first)) == first          # the length is learned here

        add.move(100, -50)
        yield 50 * US
        got = yield from send(b, [mouse_report(0, 3, 4)] * 3)
        assert unpack(got[0]) == (0, 103, -46, 0), [unpack(g) for g in got]
        assert got[1:] == [mouse_report(0, 3, 4)] * 2         # taken once, not again

        add.wheel(-2)
        add.move(-7, 9)
        yield 50 * US
        got = yield from send(b, [mouse_report(0, 0, 0, 1)] * 2)
        assert [unpack(g) for g in got] == [(0, -7, 9, -1), (0, 0, 0, 1)]

        add.buttons(on=2)
        yield 50 * US
        got = yield from send(b, [mouse_report(1, 5, 5)] * 2)
        assert [unpack(g)[0] for g in got] == [3, 3]
        add.buttons()
        yield 50 * US
        assert (yield from send(b, [mouse_report(1, 5, 5)])) == [mouse_report(1, 5, 5)]

    b.run(go(), 900 * MS)
    assert b.host.timeouts == 0 and b.host.crc_errors == 0
    assert b.dev.missed_acks == 0
    assert not b.phy_errors(), b.phy_errors()[:3]
    assert not b.contention(), b.contention()[:3]
    record(speed=speed, turnaround_max_bits=round(max(x[0] for x in b.host.turnarounds), 2))


# values whose sums are long runs of ones or zeros: stuffed bits appear and disappear
STUFF = [(-1, -1, 0, 0), (0, 0, -1, -1), (63, 127, 1, 1), (-64, -128, -1, -1),
         (0x7E00, 0x00FF, 0x01FF, -0x0100), (-300, 255, 299, -256), (0, 0, 16383, -16383),
         (16383, -16384, 16383, -16383)]


@pytest.mark.parametrize("speed", SPEEDS)
def test_bit_stuffing_changes(speed, record):
    b, add = bench(speed, 202)

    def go():
        yield from bring_up(b)
        yield from send(b, [mouse_report(0, 0, 0)])
        for px, py, ax, ay in STUFF:
            add.move(ax, ay)
            yield 50 * US
            got = yield from send(b, [mouse_report(7, px, py, -1)])
            want = lambda v: ((v + 0x8000) & 0xFFFF) - 0x8000
            assert unpack(got[0]) == (7, want(px + ax), want(py + ay), -1), (px, py, ax, ay)

    b.run(go(), 900 * MS)
    assert b.host.timeouts == 0 and b.host.crc_errors == 0
    # a packet that grew a lot can make the mouse miss the ACK; it resends
    record(speed=speed, cases=len(STUFF), device_missed_acks=b.dev.missed_acks)


@pytest.mark.parametrize("speed", SPEEDS)
@pytest.mark.parametrize("resp_bits", [2.0, 6.5])
def test_every_count_arrives_once(speed, resp_bits, record):
    """Random movement added to random small reports of both signs, which is what makes
    stuffed bits come and go.  Whatever is retried or resent on the way, the host's total
    is the mouse's total plus what was added."""
    b, add = bench(speed, 220, dev_kw=dict(resp_bits=resp_bits), host_kw=dict(timeout_bits=16))
    rng = b.rng
    sent, got = [], []
    n = 12 if speed == "ls" else 40
    added = [0, 0]

    def one(r):
        sent.append(r)
        got.extend((yield from send(b, [r])))

    def go():
        yield from bring_up(b)
        yield from one(mouse_report(0, 0, 0))
        for _ in range(n):
            ax, ay = rng.randint(-9, 9), rng.randint(-9, 9)
            added[0] += ax
            added[1] += ay
            add.move(ax, ay)
            yield 50 * US
            yield from one(mouse_report(0, rng.randint(-6, 6), rng.randint(-6, 6)))
        for _ in range(8):
            yield from one(mouse_report(0, 0, 0))

    b.run(go(), 1500 * MS)
    assert not add.stat()["moving"]
    for axis in (1, 2):
        assert sum(unpack(r)[axis] for r in got) == \
            sum(unpack(r)[axis] for r in sent) + added[axis - 1]
    assert b.host.timeouts == 0
    record(speed=speed, device_response_bits=resp_bits, reports=len(sent),
           bad_packets=b.host.crc_errors, device_missed_acks=b.dev.missed_acks)


@pytest.mark.parametrize("speed", SPEEDS)
@pytest.mark.parametrize("seed", [1, 2])
def test_slow_device_clock_error_and_nak(speed, seed, record):
    """Device clock at the end of its tolerance, its whole response allowance used, and
    NAKs in between: nothing lost, nothing added twice, no host time-out."""
    ls = speed == "ls"
    ppm = (15000 if ls else 2500) * (1 if seed == 1 else -1)
    b, add = bench(speed, 210 + seed, dev_kw=dict(ppm=ppm, resp_bits=6.5),
                   host_kw=dict(timeout_bits=16))
    total = []

    def go():
        yield from bring_up(b)
        yield from send(b, [mouse_report(0, 0, 0)])
        for i in range(6):
            add.move(11, -13)
            yield 50 * US
            total.extend((yield from b.host.poll(1, 1, 1, 0, max_polls=3)))  # made for a NAK
            total.extend((yield from send(b, [mouse_report(0, 1, 2)])))

    b.run(go(), 900 * MS)
    assert sum(unpack(r)[1] for r in total) == 6 * 12
    assert sum(unpack(r)[2] for r in total) == 6 * -11
    assert b.host.timeouts == 0 and b.host.crc_errors == 0
    worst = max(x[0] for x in b.host.turnarounds)
    assert worst < 16
    record(speed=speed, device_ppm=ppm, turnaround_max_bits=round(worst, 2),
           margin_bits=round(16 - worst, 2))


# ---- the idle mouse: it answers NAK, and the relay makes the report --------------------

def one_poll(b, tries=4):
    """Poll a mouse that has nothing queued.  [] means every poll got a NAK (or a report
    with the wrong data toggle, which a host throws away)."""
    return (yield from b.host.poll(1, 1, 1, interval(b), max_polls=tries))


def made(b, add, **kw):
    yield 50 * US
    got = yield from one_poll(b, **kw)
    return [unpack(g) for g in got]


@pytest.mark.parametrize("speed", SPEEDS)
def test_idle_mouse_gets_a_report(speed, record):
    b, add = bench(speed, 230)
    own = [mouse_report(4, i, -i) for i in range(1, 6)]          # middle button held

    def go():
        yield from bring_up(b)
        first = [mouse_report(4, 1, 1)] * 2
        assert (yield from send(b, first)) == first
        assert (yield from one_poll(b)) == []                    # nothing to add: NAK

        for ax, ay in [(100, -50), (-1, -1), (7, 9)]:
            add.move(ax, ay)
            assert (yield from made(b, add)) == [(4, ax, ay, 0)]
            assert (yield from one_poll(b)) == []                # once only

        # three made: host and mouse toggles are apart; the mouse's reports still arrive
        assert (yield from send(b, own)) == own
        add.wheel(-2)
        assert (yield from made(b, add)) == [(4, 0, 0, -2)]
        assert (yield from send(b, own)) == own                  # and in step again
        add.buttons(on=1)
        assert (yield from made(b, add)) == [(5, 0, 0, 0)]
        add.buttons()
        assert (yield from made(b, add)) == [(4, 0, 0, 0)]
        assert (yield from send(b, own)) == own

    b.run(go(), 900 * MS)
    assert b.func.delivered[1][-len(own):] == own
    assert len(b.func.delivered[1]) == 2 + 3 * len(own)          # the mouse resent nothing
    assert b.host.timeouts == 0 and b.host.crc_errors == 0
    assert b.dev.missed_acks == 0
    assert not b.phy_errors(), b.phy_errors()[:3]
    assert not b.contention(), b.contention()[:3]
    record(speed=speed, turnaround_max_bits=round(max(x[0] for x in b.host.turnarounds), 2))


@pytest.mark.parametrize("speed", SPEEDS)
@pytest.mark.parametrize("resp_bits", [2.0, 6.5])
def test_idle_and_moving_every_count_arrives_once(speed, resp_bits, record):
    """Added movement while the mouse moves and while it is still, in random order."""
    ppm = 15000 if speed == "ls" else 2500
    b, add = bench(speed, 231, dev_kw=dict(resp_bits=resp_bits, ppm=ppm if resp_bits > 3 else -ppm),
                   host_kw=dict(timeout_bits=16))
    rng = b.rng
    sent, got = [], []
    added = [0, 0]
    n = 16 if speed == "ls" else 50

    def go():
        yield from bring_up(b)
        sent.append(mouse_report(0, 0, 0))
        got.extend((yield from send(b, sent)))
        for _ in range(n):
            if rng.random() < 0.7:
                ax, ay = rng.randint(-300, 300), rng.randint(-9, 9)
                added[0] += ax
                added[1] += ay
                add.move(ax, ay)
            yield 50 * US
            if rng.random() < 0.5:
                r = mouse_report(0, rng.randint(-6, 6), rng.randint(-6, 6))
                sent.append(r)
                got.extend((yield from send(b, [r])))
            else:
                got.extend((yield from one_poll(b)))
        for _ in range(6):
            got.extend((yield from one_poll(b)))

    b.run(go(), 1500 * MS)
    assert not add.stat()["moving"]
    for axis in (1, 2):
        assert sum(unpack(r)[axis] for r in got) == \
            sum(unpack(r)[axis] for r in sent) + added[axis - 1]
    assert b.func.delivered[1] == sent                       # none of the mouse's lost
    assert b.host.timeouts == 0
    worst = max(x[0] for x in b.host.turnarounds)
    assert worst < 16
    record(speed=speed, device_response_bits=resp_bits, own_reports=len(sent),
           made_reports=len(got) - len(sent), bad_packets=b.host.crc_errors,
           turnaround_max_bits=round(worst, 2))


@pytest.mark.parametrize("speed", SPEEDS)
@pytest.mark.parametrize("frame_us", [1000, 600])
def test_idle_one_report_per_measured_frame(speed, frame_us, record):
    """The host polls many times a frame.  The relay makes one report per frame, whatever
    the frame length is: it takes it from the SOFs it sees."""
    b, add = bench(speed, 232, host_kw=dict(frame_ps=frame_us * US))
    out = {}

    def go():
        yield from bring_up(b)
        yield from send(b, [mouse_report(0, 0, 0)])
        got, sofs = [], b.host.sofs
        while b.host.sofs - sofs < 20:
            add.move(1, 0)
            yield 20 * US
            got += yield from b.host.poll(1, 1, 1, 0, max_polls=1)
        out["n"], out["frames"] = len(got), b.host.sofs - sofs

    b.run(go(), 900 * MS)
    assert out["frames"] - 3 <= out["n"] <= out["frames"] + 1, out
    assert b.host.timeouts == 0 and b.host.crc_errors == 0
    record(speed=speed, frame_us=frame_us, frames=out["frames"], reports_made=out["n"])


@pytest.mark.parametrize("speed", SPEEDS)
def test_idle_nothing_made_close_to_the_next_sof(speed, record):
    b, add = bench(speed, 233)

    def go():
        yield from bring_up(b)
        yield from send(b, [mouse_report(0, 0, 0)])
        add.move(5, 6)
        yield from b.host.idle(3 * MS)
        # a poll with room for a NAK before the SOF, but not for a report
        left = b.host.next_sof - b.sim.now - 90 * b.host.bit
        if left < 0:
            yield from b.host.idle(b.host.next_sof - b.sim.now + 10 * US)
            left = b.host.next_sof - b.sim.now - 90 * b.host.bit
        yield from b.host.idle(left)
        assert (yield from b.host.xact_in(1, 1, payload_bits=-20)) == "nak"
        assert [unpack(r) for r in (yield from one_poll(b))] == [(0, 5, 6, 0)]

    b.run(go(), 900 * MS)
    assert b.host.timeouts == 0 and b.host.crc_errors == 0


@pytest.mark.parametrize("speed", SPEEDS)
def test_idle_set_configuration_puts_the_toggles_back(speed, record):
    b, add = bench(speed, 234)
    own = [mouse_report(0, i, i) for i in range(1, 5)]

    def go():
        yield from bring_up(b)
        yield from send(b, own[:1])
        add.move(3, 3)
        assert (yield from made(b, add)) == [(0, 3, 3, 0)]       # toggles now apart
        yield from b.host.control(1, 0x00, 9, 1, 0, 0)           # SET_CONFIGURATION
        b.host.in_toggles.clear()                                # DATA0 at both ends
        add.move(2, 2)
        assert (yield from made(b, add)) == []                   # no real report yet
        got = yield from send(b, own)
        assert [unpack(g) for g in got] == [(0, 3, 3, 0)] + [unpack(r) for r in own[1:]]

    b.run(go(), 900 * MS)
    assert b.func.delivered[1][-len(own):] == own
    assert b.host.timeouts == 0 and b.host.crc_errors == 0


@pytest.mark.parametrize("speed", SPEEDS)
def test_idle_lost_ack_of_a_made_report(speed, record):
    """The host takes a made report but its ACK is damaged on the way.  The relay offers
    the movement again with the same toggle, the host throws that one away, and both
    sides are in step: the movement arrived once and the mouse's reports still do."""
    b, add = bench(speed, 235)
    own = [mouse_report(0, i, i) for i in range(1, 5)]
    got = []

    def go():
        yield from bring_up(b)
        yield from send(b, own[:1])
        corrupt_sends(b.host.port, "ack", 1)
        add.move(9, -9)
        yield 50 * US
        got.extend((yield from one_poll(b)))
        for _ in range(4):
            got.extend((yield from one_poll(b)))
        got.extend((yield from send(b, own)))

    b.run(go(), 900 * MS)
    assert [unpack(g) for g in got] == [(0, 9, -9, 0)] + [unpack(r) for r in own]
    assert b.func.delivered[1][-len(own):] == own


@pytest.mark.parametrize("speed", SPEEDS)
def test_idle_stall_still_reaches_the_host(speed, record):
    b, add = bench(speed, 236)

    def go():
        yield from bring_up(b)
        yield from send(b, [mouse_report(0, 0, 0)])
        b.func.stall_ep.add(1)
        add.move(4, 4)
        yield 50 * US
        res = []
        for _ in range(3):
            res.append((yield from b.host.xact_in(1, 1)))
            yield from b.host.idle(interval(b))
        assert "stall" in res and all(r in ("stall", "timeout") for r in res), res

    b.run(go(), 900 * MS)
