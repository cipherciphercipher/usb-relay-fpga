"""Full-speed and low-speed relay tests.

Each test drives the compiled RTL between a simulated host and a simulated device and
checks three things: the host got exactly the bytes the device holds, every packet on
one side of the relay appears byte-for-byte on the other, and nothing illegal happened
on the wires or on the ULPI pins.
"""

import pytest

import usbcodec as uc
from bench import Bench, MS, US, REAL, FAST, summarize
from usbdev import mouse_report, make_mouse, make_composite, FsLsDevice
from usbhost import HostError, Disconnected
from usbline import LineRx, LinePort, FS_BIT, LS_BIT, SE0

SPEEDS = ["fs", "ls"]


def reports(n, salt=0):
    return [mouse_report((i + salt) & 7, i * 3 - 20 + salt, 100 - i * 7, (i % 5) - 2) for i in range(n)]


def bring_up(b, addr=1):
    """Generator: wait for the device to show up, reset it, enumerate it, check what
    the host read against what the device holds."""
    host, func = b.host, b.func
    speed = yield from host.wait_connect()
    assert speed == ("ls" if b.low_speed else "fs")
    host.open_port(speed)
    b.taps(speed == "ls")
    yield from host.reset()
    info = yield from host.enumerate(addr)
    check_info(info, func)
    return info


def check_info(info, func):
    assert info["device"] == func.dev_desc
    assert info["config"] == func.cfg_desc
    assert info["strings"] == func.strings
    assert info["reports"] == func.hid_reports
    assert info["qualifier"][0] == ("ok" if func.qualifier else "stall")


def interval(b):
    return 2 * MS if b.low_speed else 1 * MS


def finish(b, record, **extra):
    """Common end-of-test checks; returns the relay timing summary."""
    b.assert_clean()
    st = summarize(b.compare_buses(), b.bit)
    ta = [x[0] for x in b.host.turnarounds]
    assert st["jitter_ns"] <= 4.3, st
    assert st["down_ns"][1] <= 70 and st["up_ns"][1] <= 70, st
    assert st["eop_err_ns"] <= 4.3, st
    assert st["worst_edge_bits"] < 0.25, st
    record(speed="ls" if b.low_speed else "fs", packets=st["packets"],
           delay_down_ns=round(st["down_ns"][1], 1), delay_up_ns=round(st["up_ns"][1], 1),
           delay_down_bits=round(st["down_bits"], 3), delay_up_bits=round(st["up_bits"], 3),
           jitter_ns=round(st["jitter_ns"], 2),
           turnaround_max_bits=round(max(ta), 2), turnaround_min_bits=round(min(ta), 2),
           host_timeouts=b.host.timeouts, host_naks=b.host.naks, host_stalls=b.host.stalls,
           xacts=b.host.xacts, **extra)
    return st


# ---- the models themselves, without the relay -----------------------------------------

@pytest.mark.parametrize("speed", SPEEDS)
def test_reference_direct(speed, record):
    b = Bench(low_speed=speed == "ls", direct=True)
    b.sim.at(1 * MS, b.dev.plug)

    def go():
        yield from bring_up(b)
        sent = reports(8)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, 8, interval(b))
        assert got == sent

    b.run(go(), 400 * MS)
    assert b.host.timeouts == 0 and b.host.crc_errors == 0
    record(speed=speed, xacts=b.host.xacts,
           turnaround_max_bits=round(max(x[0] for x in b.host.turnarounds), 2))


# ---- the relay ------------------------------------------------------------------------

@pytest.mark.parametrize("speed", SPEEDS)
def test_mouse_enumerates_and_reports(speed, record):
    b = Bench(low_speed=speed == "ls", seed=11)
    b.sim.at(3 * MS, b.dev.plug)
    n = 12 if speed == "ls" else 40

    def go():
        yield from bring_up(b)
        sent = reports(n)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, n, interval(b))
        assert got == sent
        assert list(b.func.delivered[1]) == sent

    b.run(go(), 600 * MS)
    finish(b, record, reports=n)
    assert b.dev.missed_acks == 0
    assert b.func.stats["retry"] == 0


@pytest.mark.parametrize("speed", SPEEDS)
def test_same_traffic_as_direct_connection(speed, record):
    """Run the identical session with and without the relay; apart from SOFs landing in
    slightly different places, the packet streams must be the same."""
    streams = []
    for direct in (True, False):
        b = Bench(low_speed=speed == "ls", seed=5, direct=direct)
        b.sim.at(2 * MS, b.dev.plug)

        def go():
            yield from bring_up(b)
            sent = reports(6)
            for r in sent:
                b.func.queue(1, r)
            got = yield from b.host.poll(1, 1, 6, 0)
            assert got == sent

        b.run(go(), 400 * MS)
        streams.append([p.pkt.raw for p in b.tap_h.packets if p.pkt.pid != uc.SOF])
        if not direct:
            finish(b, record)
    assert streams[0] == streams[1]
    assert len(streams[0]) > 100


@pytest.mark.parametrize("speed", SPEEDS)
def test_naks_and_stalls_pass_through(speed, record):
    """The device NAKs control data stages and interrupt polls, and STALLs a request it
    does not support.  The host must see every one of them: the relay answers nothing
    itself."""
    func = make_mouse(speed == "ls")
    func.ctrl_naks = 3
    func.int_naks = 2
    b = Bench(low_speed=speed == "ls", seed=21, func=func)
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        yield from bring_up(b)
        sent = reports(5)
        for r in sent:
            func.queue(1, r)
        got = yield from b.host.poll(1, 1, 5, interval(b))
        assert got == sent
        # the queue is empty now: every poll must come back as a NAK from the device
        before = func.stats["nak"]
        got = yield from b.host.poll(1, 1, 1, 0, max_polls=25)
        assert got == []
        assert func.stats["nak"] - before == 25

    b.run(go(), 900 * MS)
    finish(b, record, device_naks=func.stats["nak"], device_stalls=func.stats["stall"])
    assert b.host.naks == func.stats["nak"] > 60
    assert b.host.stalls == func.stats["stall"] == 1
    hs = [p.pkt.pid for p in b.tap_h.packets]
    assert hs.count(uc.NAK) == func.stats["nak"]
    assert hs.count(uc.STALL) == 1
    # every data packet the device sent was acknowledged by the host, through the relay
    assert hs.count(uc.ACK) == func.stats["ack"] + func.stats["setup"] + sum(
        1 for p in b.tap_h.packets if p.pkt.pid == uc.OUT)


@pytest.mark.parametrize("speed", SPEEDS)
@pytest.mark.parametrize("resp_bits", [6.5, 7.5])
def test_slow_device_inside_timeout(speed, resp_bits, record):
    """A device that uses its whole response allowance (6.5 bit times, or 7.5 with a
    captive cable) against a host that gives up at 16 bit times, the least the
    specification allows."""
    b = Bench(low_speed=speed == "ls", seed=31, dev_kw=dict(resp_bits=resp_bits),
              host_kw=dict(timeout_bits=16))
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        yield from bring_up(b)
        sent = reports(6)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, 6, interval(b))
        assert got == sent

    b.run(go(), 600 * MS)
    st = finish(b, record, device_response_bits=resp_bits)
    worst = max(x[0] for x in b.host.turnarounds)
    assert worst < 16
    # the relay's own share of the turn-around: both directions together
    assert worst - resp_bits < (1.5 if speed == "fs" else 0.3)
    assert b.host.timeouts == 0 and b.dev.missed_acks == 0
    record(relay_share_bits=round(worst - resp_bits, 2), margin_bits=round(16 - worst, 2))


@pytest.mark.parametrize("speed", SPEEDS)
def test_too_slow_device_times_out_like_without_relay(speed, record):
    """A device that answers after 17 bit times is broken.  The host must time out on
    it with the relay exactly as it does without: the relay must not hide the failure by
    answering for it, and the late answer must still come through, late."""
    outcomes = []
    for direct in (True, False):
        b = Bench(low_speed=speed == "ls", seed=41, direct=direct, dev_kw=dict(resp_bits=17.0))
        b.sim.at(2 * MS, b.dev.plug)

        def go():
            host = b.host
            sp = yield from host.wait_connect()
            host.open_port(sp)
            b.taps(sp == "ls")
            yield from host.reset()
            n0 = len(b.tap_h.packets)
            r = yield from host.xact_in(0, 0)       # one IN, no retry; the device will NAK it
            yield 80 * host.bit
            late = [p for p in b.tap_h.packets[n0:] if p.pkt is not None and p.pkt.pid == uc.NAK]
            return r, len(late)

        res, late = b.run(go(), 300 * MS)
        outcomes.append((res, b.host.timeouts, late))
        if not direct:
            assert not b.phy_errors()
    assert outcomes[0] == outcomes[1] == ("timeout", 1, 1), outcomes
    record(speed=speed, direct=outcomes[0], relay=outcomes[1])


@pytest.mark.parametrize("speed", SPEEDS)
def test_unplug_and_replug(speed, record):
    """Unplug the mouse while it is being polled, plug it back in, and then plug in a
    mouse of the other speed.  The host must see each unplug and each new device."""
    ls = speed == "ls"
    b = Bench(low_speed=ls, seed=51)
    sim, host = b.sim, b.host
    b.sim.at(2 * MS, b.dev.plug)
    times = {}

    def go():
        yield from bring_up(b)
        for r in reports(50):
            b.func.queue(1, r)
        got = yield from host.poll(1, 1, 3, interval(b))
        assert got == reports(50)[:3]

        # --- unplug in the middle of polling ---
        t_unplug = sim.now + 300 * US
        sim.at(t_unplug, b.dev.unplug)
        try:
            yield from host.poll(1, 1, 40, interval(b))
            raise AssertionError("host never noticed the unplug")
        except (Disconnected, HostError):
            pass
        gone = yield from host.wait_disconnect(5 * MS)
        assert gone or b.bus_h.state == SE0
        times["unplug_to_host_se0_us"] = (
            next(t for t, dp, dm in reversed(b.bus_h.log) if (dp, dm) == SE0) - t_unplug) / US
        assert b.status()["running"] == 0
        b.func.in_q[1].clear()              # the mouse forgets its unsent reports
        yield 3 * MS

        # --- same mouse again ---
        b.dev.plug()
        t0 = sim.now
        info = yield from bring_up(b)
        times["replug_to_enumerated_ms"] = (sim.now - t0) / MS
        b.func.queue(1, reports(1, 9)[0])
        got = yield from host.poll(1, 1, 1, interval(b))
        assert got == reports(1, 9)

        # --- a mouse of the other speed ---
        b.dev.unplug()
        try:
            yield from host.idle(4 * MS)
        except Disconnected:
            pass
        yield from host.wait_disconnect(5 * MS)
        yield 2 * MS
        other = make_mouse(not ls, name="other")
        dev2 = FsLsDevice(sim, b.bus_d, 1, other, not ls, b.rng)
        dev2.plug()
        sp = yield from host.wait_connect()
        assert sp == ("fs" if ls else "ls")
        host.open_port(sp)
        yield from host.reset()
        info = yield from host.enumerate(2)
        check_info(info, other)
        other.queue(1, reports(1, 3)[0])
        got = yield from host.poll(2, 1, 1, 2 * MS)
        assert got == reports(1, 3)

    b.run(go(), 1500 * MS)
    assert not b.phy_errors(), b.phy_errors()[:3]
    assert not b.contention(), b.contention()[:3]
    assert times["unplug_to_host_se0_us"] < 100
    record(speed=speed, **{k: round(v, 2) for k, v in times.items()})


@pytest.mark.parametrize("speed", SPEEDS)
@pytest.mark.parametrize("seed", [1, 2, 3, 4])
def test_clock_tolerance_jitter_and_skew(speed, seed, record):
    """Host and device clocks at opposite ends of their tolerance, edges with jitter and
    D+/D- skew (brief false SE0/SE1 at every crossover), random phase against the FPGA
    clock."""
    ls = speed == "ls"
    dev_ppm = (15000 if ls else 2500) * (1 if seed % 2 else -1)
    host_ppm = 500 * (-1 if seed % 2 else 1)
    b = Bench(low_speed=ls, seed=100 + seed,
              host_kw=dict(ppm=host_ppm, skew_ps=9000 if not ls else 12000, jitter_ps=1500),
              dev_kw=dict(ppm=dev_ppm, skew_ps=9000 if not ls else 12000, jitter_ps=2000,
                          resp_bits=2.0 + seed))
    b.sim.at(2 * MS + b.rng.randint(0, 100000), b.dev.plug)

    def go():
        yield from bring_up(b)
        sent = reports(6, seed)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, 6, interval(b))
        assert got == sent

    b.run(go(), 600 * MS)
    b.assert_clean()
    st = summarize(b.compare_buses(), b.bit)
    # jitter here includes the skew the sources add themselves; the receivers decide
    assert st["worst_edge_bits"] < 0.3, st
    assert b.dev.missed_acks == 0 and b.dev.bad_packets == 0
    record(speed=speed, host_ppm=host_ppm, device_ppm=dev_ppm,
           worst_edge_error_bits=round(st["worst_edge_bits"], 3),
           turnaround_max_bits=round(max(x[0] for x in b.host.turnarounds), 2))


@pytest.mark.parametrize("speed", SPEEDS)
def test_ulpi_link_survives_awkward_phy(speed, record):
    """PHY that throttles NXT and interrupts register writes with RXCMDs."""
    b = Bench(low_speed=speed == "ls", seed=61, phy_kw=dict(nxt_throttle=0.7, abort_prob=0.35))
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        yield from bring_up(b)
        b.func.queue(1, reports(1)[0])
        got = yield from b.host.poll(1, 1, 1, interval(b))
        assert got == reports(1)

    b.run(go(), 400 * MS)
    finish(b, record, aborted_writes=b.phy_h.aborted_writes + b.phy_d.aborted_writes)
    assert b.phy_h.aborted_writes + b.phy_d.aborted_writes > 0
    fc = 0x46 if speed == "ls" else 0x45
    assert b.phy_h.func_ctrl == fc and b.phy_d.func_ctrl == fc
    assert b.phy_h.otg_ctrl == 0x00 and b.phy_d.otg_ctrl == 0x66


def test_phy_that_keeps_dir_low_in_serial_mode(record):
    """Some PHYs may not raise DIR in serial mode.  The link must still get there."""
    b = Bench(seed=62, phy_kw=dict(dir_in_serial=False))
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        yield from bring_up(b)
        b.func.queue(1, reports(1)[0])
        got = yield from b.host.poll(1, 1, 1, 1 * MS)
        assert got == reports(1)

    b.run(go(), 400 * MS)
    assert not b.contention()
    assert b.host.timeouts == 0
    record(pin_fight=b.phy_h.pin_fight_cycles + b.phy_d.pin_fight_cycles)


@pytest.mark.parametrize("speed", SPEEDS)
def test_device_present_at_power_up(speed, record):
    b = Bench(low_speed=speed == "ls", seed=71)
    b.dev.plug()

    def go():
        yield from bring_up(b)
        b.func.queue(1, reports(1)[0])
        got = yield from b.host.poll(1, 1, 1, interval(b))
        assert got == reports(1)

    b.run(go(), 400 * MS)
    finish(b, record)


@pytest.mark.parametrize("speed", SPEEDS)
def test_bus_reset_is_forwarded_and_re_enumeration_works(speed, record):
    b = Bench(low_speed=speed == "ls", seed=81)
    b.sim.at(2 * MS, b.dev.plug)
    widths = []

    def go():
        yield from bring_up(b)
        for k in range(3):
            n0 = b.func.resets
            t0 = b.sim.now
            yield from b.host.reset(700 * US + k * 300 * US)
            assert b.func.resets == n0 + 1
            assert b.func.addr == 0
            hr = [r for r in b.tap_h.resets if r[0] >= t0 - 1000][-1]
            dr = [r for r in b.tap_d.resets if r[0] >= t0 - 1000][-1]
            widths.append(((hr[1] - hr[0]) / US, (dr[1] - dr[0]) / US))
            info = yield from b.host.enumerate(3 + k, second_reset=False)
            check_info(info, b.func)
        b.func.queue(1, reports(1)[0])
        got = yield from b.host.poll(5, 1, 1, interval(b))
        assert got == reports(1)

    b.run(go(), 900 * MS)
    b.assert_clean()
    for h, d in widths:
        assert abs(h - d) < 0.2, widths
    record(speed=speed, reset_width_host_us=[round(w[0], 1) for w in widths],
           reset_width_device_us=[round(w[1], 1) for w in widths])


def test_low_speed_keep_alives_reach_the_device(record):
    b = Bench(low_speed=True, seed=91)
    b.sim.at(2 * MS, b.dev.plug)
    count = [0, 0]

    def go():
        yield from bring_up(b)
        b.tap_h.keepalive._waiters.append(lambda e, v: None)
        h0, d0 = len(ka_h), len(ka_d)
        yield from b.host.idle(20 * MS)
        count[0], count[1] = len(ka_h) - h0, len(ka_d) - d0

    ka_h, ka_d = [], []

    def hook(lst, tap):
        def f(ev, v):
            lst.append(v)
            tap.keepalive._waiters.append(f)
        return f

    def go2():
        sp = yield from b.host.wait_connect()
        b.host.open_port(sp)
        b.taps(True)
        b.tap_h.keepalive._waiters.append(hook(ka_h, b.tap_h))
        b.tap_d.keepalive._waiters.append(hook(ka_d, b.tap_d))
        yield from b.host.reset()
        yield from b.host.idle(25 * MS)

    b.run(go2(), 300 * MS)
    b.assert_clean()
    assert len(ka_h) >= 24 and len(ka_h) == len(ka_d)
    for (h0, h1), (d0, d1) in zip(ka_h, ka_d):
        assert abs((h1 - h0) - (d1 - d0)) < 4300        # SE0 width kept within one sample
    record(keepalives=len(ka_d))


@pytest.mark.parametrize("speed", SPEEDS)
def test_suspend_resume_and_remote_wakeup(speed, record):
    """Bus goes idle (suspend), host resumes it; then the device wakes the host."""
    ls = speed == "ls"
    b = Bench(low_speed=ls, seed=95)
    b.sim.at(2 * MS, b.dev.plug)
    sim, host = b.sim, b.host
    seen = {}

    def go():
        yield from bring_up(b)
        port, dport = host.port, b.dev.port
        J, K = port.J, port.K
        bit = host.bit

        # ---- suspend: no traffic at all for 5 ms ----
        yield 5 * MS
        assert b.bus_d.state == J and b.bus_h.state == J
        assert b.status()["running"] == 1

        # ---- host resume: K for 20 ms, then a low-speed EOP ----
        port.mute = True
        t0 = sim.now
        b.bus_h.drive(0, K)
        yield 20 * MS
        assert b.bus_d.state == K
        b.bus_h.drive(0, SE0)
        yield 2 * LS_BIT
        b.bus_h.drive(0, J)
        yield LS_BIT if ls else FS_BIT
        port.release()
        kd = [(t, dp, dm) for t, dp, dm in b.bus_d.log if t >= t0]
        seen["resume_k_delay_ns"] = (kd[0][0] - t0) / 1000
        assert (kd[0][1], kd[0][2]) == K
        host.next_sof = sim.now + 100 * US
        yield from host.idle(3 * MS)
        b.func.queue(1, reports(1)[0])
        got = yield from host.poll(1, 1, 1, interval(b))
        assert got == reports(1)

        # ---- suspend again, then the device signals remote wake-up ----
        yield 5 * MS
        dport.mute = True
        port.mute = True
        t1 = sim.now
        b.bus_d.drive(1, K)                 # device drives K for 5 ms
        yield 900 * US
        assert b.bus_h.state == K           # relayed upstream
        seen["wake_k_delay_ns"] = (next(t for t, dp, dm in b.bus_h.log if t >= t1) - t1) / 1000
        b.bus_h.drive(0, K)                 # host takes over: resume for 20 ms
        yield 4100 * US
        b.bus_d.drive(1, None)              # device lets go; host is still driving K
        yield 200 * US
        assert b.bus_d.state == K           # ...and the relay now drives K towards the device
        yield 16 * MS
        b.bus_h.drive(0, SE0)
        yield 2 * LS_BIT
        b.bus_h.drive(0, J)
        yield LS_BIT if ls else FS_BIT
        port.release()
        dport.release()
        host.next_sof = sim.now + 100 * US
        yield from host.idle(3 * MS)
        b.func.queue(1, reports(1, 4)[0])
        got = yield from host.poll(1, 1, 1, interval(b))
        assert got == reports(1, 4)

    b.run(go(), 900 * MS)
    assert not b.phy_errors()
    # the hand-over from device-driven to host-driven K may overlap for a moment
    worst = max([c[2] - c[1] for c in b.contention()] or [0])
    assert worst < 100_000, b.contention()
    assert b.host.timeouts == 0
    record(speed=speed, worst_overlap_ns=worst / 1000, **{k: round(v, 1) for k, v in seen.items()})


def test_every_packet_type_and_length(record):
    """Raw packets in both directions: every PID, lengths from 0 to 1023 bytes, the worst
    bit-stuffing patterns, back-to-back with the minimum gap."""
    b = Bench(seed=77)
    b.sim.at(2 * MS, b.dev.plug)
    rng = b.rng
    sim = b.sim
    got_d, got_h = [], []

    def go():
        host = b.host
        sp = yield from host.wait_connect()
        host.open_port(sp)
        b.taps(False)
        yield from host.reset(500 * US)
        b.dev.port.mute = True              # the scripted device below takes over
        b.dev._gen += 1
        hp = host.port
        dp = LinePort(sim, b.bus_d, 1, False, FS_BIT, rng)
        payloads = [b"", b"\x00", b"\xff" * 8, b"\x00" * 64, b"\xff" * 64, b"\x7e" * 33,
                    bytes(rng.getrandbits(8) for _ in range(1023)), b"\xff" * 1023,
                    bytes(range(256)) * 3]
        down = [uc.token(uc.OUT, 127, 15), uc.token(uc.SETUP, 0, 0), uc.token(uc.IN, 85, 10),
                uc.token(uc.PING, 1, 1), uc.sof(0x7FF), uc.split(127, 1, 127, 1, 1, 3),
                uc.handshake(uc.ACK)]
        down += [uc.data(pid, p) for pid in (uc.DATA0, uc.DATA1, uc.DATA2, uc.MDATA) for p in payloads[:6]]
        down += [uc.data(uc.DATA0, p) for p in payloads[6:]]
        up = [uc.handshake(x) for x in (uc.ACK, uc.NAK, uc.STALL, uc.NYET, uc.ERR)]
        up += [uc.data(uc.DATA1, p) for p in payloads]
        for raw in down:
            t = yield from hp.send(raw)
            yield t + 2 * FS_BIT - sim.now          # minimum inter-packet gap
        yield 10 * FS_BIT
        hp.mute = False
        for raw in up:
            t = yield from dp.send(raw)
            yield t + 2 * FS_BIT - sim.now
        # ping-pong: token down, data up two bit times later, handshake down two later
        for i in range(30):
            t = yield from hp.send(uc.token(uc.IN, i, i & 15))
            yield t + 2 * FS_BIT - sim.now - 1000
            t = yield from dp.send(uc.data(uc.DATA0 if i & 1 else uc.DATA1, bytes([i] * (i % 9))))
            yield t + 2 * FS_BIT - sim.now - 1000
            t = yield from hp.send(uc.handshake(uc.ACK))
            yield t + 2 * FS_BIT - sim.now
        return len(down), len(up)

    nd, nu = b.run(go(), 400 * MS)
    b.assert_clean()
    st = summarize(b.compare_buses(), FS_BIT)
    assert st["packets"] == nd + nu + 90 + b.host.sofs      # plus the SOFs after the reset
    assert st["jitter_ns"] <= 4.3
    record(packets=st["packets"], longest_bytes=1023, jitter_ns=round(st["jitter_ns"], 2))


@pytest.mark.parametrize("speed", SPEEDS)
def test_line_noise_is_not_turned_into_traffic(speed, record):
    """Glitches shorter than a valid symbol on either bus must not make the relay drive
    anything, and a longer burst of rubbish must not wedge it."""
    ls = speed == "ls"
    b = Bench(low_speed=ls, seed=97)
    b.sim.at(2 * MS, b.dev.plug)
    rng = b.rng
    sim = b.sim

    def go():
        host = b.host
        yield from bring_up(b)
        host.framing = False
        yield 1 * MS if not ls else 3 * MS
        J, K = host.port.J, host.port.K
        host.port.mute = True
        b.dev.port.mute = True
        hlog, dlog = len(b.bus_h.log), len(b.bus_d.log)
        # 1. glitches of 2 to 12 ns towards K and towards SE0, on each side in turn
        for i in range(40):
            bus, end, other = ((b.bus_h, 0, b.bus_d), (b.bus_d, 1, b.bus_h))[i & 1]
            n0 = len(other.log)
            bus.drive(end, K if i & 2 else SE0)
            yield rng.randint(2_000, 12_000)
            bus.drive(end, J)
            yield 300
            bus.drive(end, None)
            yield 3 * US
            assert len(other.log) == n0, f"glitch {i} was repeated onto the other bus"
        # 2. a burst of rubbish from the device side with no end of packet
        b.bus_d.drive(1, K)
        yield 40 * host.bit
        b.bus_d.drive(1, None)
        yield 40 * LS_BIT
        assert b.status()["dir"] == 0, "relay did not let go after a packet with no end"
        host.port.release()
        b.dev.port.mute = False
        b.dev.port._lvl = "J"
        host.next_sof = sim.now + 50 * US
        host.framing = True
        yield from host.idle(2 * MS)
        b.func.queue(1, reports(1)[0])
        got = yield from host.poll(1, 1, 1, interval(b))
        assert got == reports(1)

    b.run(go(), 600 * MS)
    assert not b.phy_errors()
    assert b.host.timeouts == 0
    record(speed=speed, glitches=40)


@pytest.mark.slow
@pytest.mark.parametrize("speed", SPEEDS)
def test_real_world_timing(speed, record):
    """Same as the mouse test, with nothing shortened: the relay built with its real
    100 ms attach debounce and 10 ms PHY start-up, a host with a 100 ms debounce, 20 ms
    resets and 10 ms recovery."""
    ls = speed == "ls"
    b = Bench(low_speed=ls, seed=7, params=REAL,
              host_kw=dict(t_debounce=100 * MS, t_reset=20 * MS, t_recovery=10 * MS))
    b.sim.at(15 * MS, b.dev.plug)
    marks = {}

    def go():
        sp = yield from b.host.wait_connect()
        marks["plug_to_host_connect_ms"] = (b.sim.now - 15 * MS) / MS
        b.host.open_port(sp)
        b.taps(ls)
        yield from b.host.reset()
        info = yield from b.host.enumerate(1)
        check_info(info, b.func)
        marks["plug_to_enumerated_ms"] = (b.sim.now - 15 * MS) / MS
        sent = reports(10)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, 10, interval(b))
        assert got == sent

    b.run(go(), 3000 * MS)
    finish(b, record, **{k: round(v, 1) for k, v in marks.items()})
    # relay debounce (100 ms) + host debounce (100 ms)
    assert 195 < marks["plug_to_host_connect_ms"] < 215
