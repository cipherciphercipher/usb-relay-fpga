"""High-speed relay tests.

At high speed the two PHYs run in ULPI synchronous mode and the relay forwards bytes
(hs_channel), each on the clock edge that samples it.  The simulated PHYs have the
pipeline delays the ULPI specification allows; the simulated host gives up 736 bit times
after the end of its packet, the least USB 2.0 section 7.1.19 permits.
"""

import pytest

import usbcodec as uc
from bench import Bench, MS, US, REAL, HSFAST, HOST_HS, HOST_FAST, compare_hs
from kernel import T60
from usbdev import mouse_report, make_mouse
from usbdevice import UsbDevice
from usbhost import HostError, Disconnected, Target
from usbline import HS_BIT, SE0, J_FS, K_FS, HsPort

# ULPI 1.1 table of PHY pipeline delays at high speed, in 60 MHz clocks:
#   receive 3..8, transmit start 1..2.  "typical" is the middle of the range.
PHY = {
    "fastest": dict(hs_rx_delay=3, hs_tx_start=1, hs_rx_end=3),
    "typical": dict(hs_rx_delay=6, hs_tx_start=2, hs_rx_end=6),
    "slowest": dict(hs_rx_delay=8, hs_tx_start=2, hs_rx_end=8),
}


def reports(n, salt=0):
    return [mouse_report((i + salt) & 7, i * 3 - 20 + salt, 100 - i * 7, (i % 5) - 2) for i in range(n)]


def hs_bench(seed=1, phy="typical", host_kw=None, dev_kw=None, func=None, direct=False,
             params=HSFAST, phy_kw=None):
    hk = dict(HOST_HS)
    hk.update(host_kw or {})
    dk = dict(hs_capable=True)
    dk.update(dev_kw or {})
    pk = dict(PHY[phy])
    pk.update(phy_kw or {})
    return Bench(seed=seed, params=params, direct=direct, host_kw=hk, dev_kw=dk,
                 phy_kw=pk, func=func)


def check_info(info, func):
    assert info["device"] == func.dev_desc
    assert info["config"] == func.cfg_desc
    assert info["strings"] == func.strings
    assert info["reports"] == func.hid_reports
    assert info["qualifier"][0] == ("ok" if func.qualifier else "stall")


def bring_up(b, addr=1, expect="hs"):
    host = b.host
    sp = yield from host.wait_connect()
    assert sp == "fs"                       # high-speed devices attach as full speed
    host.open_port(sp)
    link = yield from host.reset()
    assert link == expect, f"link came up at {link}, relay {b.status()}"
    assert b.dev.speed == expect
    info = yield from host.enumerate(addr)
    check_info(info, b.func)
    assert host.speed == expect
    return info


def finish(b, record, **extra):
    assert not b.phy_errors(), b.phy_errors()[:4]
    assert not b.contention(), b.contention()[:4]
    assert not b.bus_h.hs_collisions and not b.bus_d.hs_collisions
    assert b.host.timeouts == 0 and b.host.crc_errors == 0, b.host.log[-4:]
    for p in b.phys:
        assert p.pin_fight_cycles == 0
    st = compare_hs(b)
    s = b.status()
    assert s["drop_down"] == 0 and s["drop_up"] == 0, s
    ta = [x[0] for x in b.host.turnarounds]
    record(speed="hs", packets=st["packets"],
           delay_down_bits=round(max(st["down_sop"]), 1), delay_up_bits=round(max(st["up_sop"]), 1),
           delay_down_min_bits=round(min(st["down_sop"]), 1), delay_up_min_bits=round(min(st["up_sop"]), 1),
           turnaround_max_bits=round(max(ta), 1), turnaround_min_bits=round(min(ta), 1),
           host_naks=b.host.naks, host_stalls=b.host.stalls, host_nyets=b.host.nyets,
           xacts=b.host.xacts, **extra)
    return st


# ---- the models themselves ------------------------------------------------------------

def test_hs_reference_direct(record):
    b = hs_bench(direct=True)
    b.sim.at(1 * MS, b.dev.plug)

    def go():
        yield from bring_up(b)
        sent = reports(10)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, 10, 125 * US)
        assert got == sent

    b.run(go(), 400 * MS)
    assert b.host.timeouts == 0
    record(speed="hs", turnaround_max_bits=round(max(x[0] for x in b.host.turnarounds), 1))


# ---- the relay ------------------------------------------------------------------------

def test_hs_mouse_enumerates_and_reports(record):
    b = hs_bench(seed=11)
    b.sim.at(3 * MS, b.dev.plug)

    def go():
        yield from bring_up(b)
        sent = reports(40)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, 40, 125 * US)
        assert got == sent
        assert list(b.func.delivered[1]) == sent

    b.run(go(), 600 * MS)
    finish(b, record, reports=40)
    assert b.dev.missed_acks == 0 and b.func.stats["retry"] == 0
    assert b.status()["hs"] == 1


@pytest.mark.parametrize("phy", ["fastest", "typical", "slowest"])
@pytest.mark.parametrize("resp_bits", [8, 192])
def test_hs_turnaround_budget(phy, resp_bits, record):
    """Device answering as fast (8 bit times) and as slowly (192) as high speed allows,
    PHYs at each end of the ULPI pipeline-delay range, host timing out at 736."""
    b = hs_bench(seed=31, phy=phy, dev_kw=dict(hs_resp_bits=resp_bits),
                 host_kw=dict(hs_timeout_bits=736))
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        yield from bring_up(b)
        sent = reports(8)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, 8, 125 * US)
        assert got == sent

    b.run(go(), 600 * MS)
    st = finish(b, record, phy=phy, device_response_bits=resp_bits)
    worst = max(x[0] for x in b.host.turnarounds)
    assert worst < 736
    assert b.dev.missed_acks == 0
    hw = max(b.dev.handshake_waits)
    assert hw < 736
    record(relay_share_bits=round(worst - resp_bits, 1), margin_bits=round(736 - worst, 1),
           device_waits_for_ack_bits=round(hw, 1))


def test_hs_naks_stall_nyet_and_ping_pass_through(record):
    func = make_mouse(hs_capable=True, mps0=64)
    func.ctrl_naks = 3
    func.int_naks = 2
    func.nyet_out = True
    b = hs_bench(seed=21, func=func)
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        info = yield from bring_up(b)
        dev = info["target"]
        sent = reports(5)
        for r in sent:
            func.queue(1, r)
        got = yield from b.host.poll(1, 1, 5, 125 * US)
        assert got == sent
        before = func.stats["nak"]
        got = yield from b.host.poll(1, 1, 1, 0, max_polls=25)
        assert got == [] and func.stats["nak"] - before == 25
        # a request the device does not support: STALL
        st, _ = yield from b.host.get_descriptor(dev, 0x0F, 0, 5)
        assert st == "stall"
        # control OUT with a data stage: the device answers NYET, the host PINGs
        blob = bytes(range(150))
        st, _ = yield from b.host.control(dev, 0x21, 0x09, 0x0200, 0, len(blob), data=blob)
        assert st == "ok"
        assert func.out_received == blob

    b.run(go(), 900 * MS)
    st = finish(b, record, device_naks=func.stats["nak"], device_stalls=func.stats["stall"],
                device_nyets=func.stats.get("nyet", 0), device_pings=func.stats.get("ping", 0))
    assert b.host.naks == func.stats["nak"] > 60
    assert b.host.stalls == func.stats["stall"] == 1
    assert b.host.nyets == func.stats["nyet"] == 3
    assert func.stats["ping"] >= 2
    for name in ("NAK", "STALL", "NYET", "PING", "ACK"):
        assert st["pids"].get(name, 0) > 0, st["pids"]
    # The one-poll hold shifts interrupt NAKs: the relay NAKs the host while storing the
    # first report of a burst, and hands over a stored report on a poll where the device
    # itself NAKs.  Those held transactions are not byte-for-byte pairs, so compare_hs
    # does not count them here.  The cumulative balance still holds (asserted at line 185:
    # host NAKs == device NAKs); the byte-matched pass-through NAKs are a subset.
    assert 0 < st["pids"]["NAK"] <= func.stats["nak"]


def test_hs_too_slow_device_times_out_like_without_relay(record):
    """A device answering after 800 bit times is broken; the relay must not hide it by
    answering in its place, and must still pass the late answer on."""
    outcomes = []
    for direct in (True, False):
        b = hs_bench(seed=41, direct=direct, dev_kw=dict(hs_resp_bits=800))
        b.sim.at(2 * MS, b.dev.plug)

        def go():
            host = b.host
            sp = yield from host.wait_connect()
            host.open_port(sp)
            link = yield from host.reset()
            assert link == "hs"
            t0 = b.sim.now
            r = yield from host.xact_in(0, 0)       # one IN, no retry; the device will NAK it
            yield 2000 * HS_BIT
            late = [x for x in b.bus_h.hs_log if x[0] >= t0 and x[2] == 1 and (x[3][0] & 0xF) == uc.NAK]
            return r, len(late)

        res, late = b.run(go(), 300 * MS)
        outcomes.append((res, b.host.timeouts, late))
    assert outcomes[0] == outcomes[1] == ("timeout", 1, 1), outcomes
    record(direct=outcomes[0], relay=outcomes[1])


def test_hs_device_on_full_speed_only_host(record):
    """High-speed-capable mouse, host that never chirps back: everything runs at full
    speed through the bit-level repeater."""
    b = hs_bench(seed=51, host_kw=dict(hs_capable=False, t_reset=15 * MS))
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        info = yield from bring_up(b, expect="fs")
        sent = reports(6)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, 6, 1 * MS)
        assert got == sent

    b.run(go(), 600 * MS)
    assert not b.phy_errors() and not b.contention()
    assert b.host.timeouts == 0
    s = b.status()
    assert s["hs"] == 0 and s["dev_hs"] == 1 and s["running"] == 1
    assert b.dev.speed == "fs"
    record(speed="fs", device_chirps=b.dev.chirps,
           turnaround_max_bits=round(max(x[0] for x in b.host.turnarounds), 2))


def test_full_speed_only_device_on_hs_host(record):
    """Full-speed mouse on a high-speed-capable host: the relay must not chirp."""
    b = hs_bench(seed=52, dev_kw=dict(hs_capable=False))
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        yield from bring_up(b, expect="fs")
        sent = reports(6)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, 6, 1 * MS)
        assert got == sent

    b.run(go(), 600 * MS)
    assert not b.phy_errors() and not b.contention()
    assert b.host.timeouts == 0
    assert not b.bus_h.hs_chirp_log, "the relay chirped at the host for a full-speed device"
    assert b.status()["dev_hs"] == 0
    record(speed="fs")


def test_hs_unplug_and_replug(record):
    b = hs_bench(seed=61)
    sim, host = b.sim, b.host
    sim.at(2 * MS, b.dev.plug)
    times = {}

    def go():
        yield from bring_up(b)
        for r in reports(100):
            b.func.queue(1, r)
        got = yield from host.poll(1, 1, 3, 125 * US)
        assert got == reports(100)[:3]

        t_unplug = sim.now + 200 * US
        sim.at(t_unplug, b.dev.unplug)
        try:
            yield from host.poll(1, 1, 90, 125 * US)
            raise AssertionError("host never noticed the unplug")
        except (Disconnected, HostError):
            pass
        times["unplug_to_host_notice_us"] = (sim.now - t_unplug) / US
        assert b.status()["hs"] == 0
        b.func.in_q[1].clear()
        host.framing = False
        b.bus_h.set_hs_term(0, False)           # host port back to "nothing attached"
        yield 5 * MS
        assert b.bus_h.state == SE0
        host.framing = True

        # same mouse again: must come back at high speed
        b.dev.plug()
        t0 = sim.now
        yield from bring_up(b)
        times["replug_to_enumerated_ms"] = (sim.now - t0) / MS
        b.func.queue(1, reports(1, 9)[0])
        got = yield from host.poll(1, 1, 1, 125 * US)
        assert got == reports(1, 9)

        # swap for a low-speed mouse
        b.dev.unplug()
        try:
            yield from host.idle(3 * MS)
        except Disconnected:
            pass
        host.framing = False
        b.bus_h.set_hs_term(0, False)
        yield 5 * MS
        host.framing = True
        other = make_mouse(True, name="ls-mouse")
        dev2 = UsbDevice(sim, b.bus_d, 1, other, True, b.rng)
        dev2.plug()
        sp = yield from host.wait_connect()
        assert sp == "ls"
        host.open_port(sp)
        link = yield from host.reset()
        assert link == "ls"
        info = yield from host.enumerate(2)
        check_info(info, other)
        other.queue(1, reports(1, 3)[0])
        got = yield from host.poll(2, 1, 1, 2 * MS)
        assert got == reports(1, 3)

    b.run(go(), 2500 * MS)
    assert not b.phy_errors(), b.phy_errors()[:3]
    assert not b.contention(), b.contention()[:3]
    assert times["unplug_to_host_notice_us"] < 1000
    record(**{k: round(v, 2) for k, v in times.items()})


def test_hs_bus_reset_and_re_enumeration(record):
    b = hs_bench(seed=71)
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        yield from bring_up(b)
        for k in range(2):
            n0 = b.func.resets
            link = yield from b.host.reset()
            assert link == "hs" and b.dev.speed == "hs"
            assert b.func.resets > n0 and b.func.addr == 0
            info = yield from b.host.enumerate(3 + k, second_reset=False)
            check_info(info, b.func)
        b.func.queue(1, reports(1)[0])
        got = yield from b.host.poll(4, 1, 1, 125 * US)
        assert got == reports(1)

    b.run(go(), 900 * MS)
    finish(b, record, resets=3)


def test_hs_suspend_resume_and_remote_wakeup(record):
    """High-speed suspend (3 ms of silence, both sides fall back to full-speed idle),
    host resume, and remote wake-up from the device."""
    b = hs_bench(seed=81)
    sim, host = b.sim, b.host
    sim.at(2 * MS, b.dev.plug)
    seen = {}

    def host_suspend():
        host.framing = False
        yield 3 * MS
        b.bus_h.set_hs_term(0, False)           # port goes to full-speed idle
        yield 3 * MS

    def host_resume(ms=20):
        b.bus_h.drive(0, K_FS)
        yield ms * MS
        b.bus_h.set_hs_term(0, True)            # resume ends in high-speed idle
        b.bus_h.drive(0, None)
        t_end = sim.now
        yield 20 * US
        host.next_sof = sim.now + 50 * US
        host.framing = True
        return t_end

    def go():
        yield from bring_up(b)
        b.func.queue(1, reports(1)[0])
        assert (yield from host.poll(1, 1, 1, 125 * US)) == reports(1)

        # ---- suspend ----
        yield from host_suspend()
        assert b.dev.suspends == 1 and b.dev.speed == "hs"
        assert b.bus_h.state == J_FS and b.bus_d.state == J_FS
        s = b.status()
        assert s["hs"] == 0 and s["running"] == 1, s

        # ---- host resume ----
        t0 = sim.now
        t_end = yield from host_resume()
        assert b.dev.resumes == 1
        kd = [t for t, dp, dm in b.bus_d.log if t >= t0 and (dp, dm) == K_FS]
        seen["resume_k_delay_ns"] = (kd[0] - t0) / 1000
        yield from host.idle(1 * MS)
        assert b.status()["hs"] == 1
        b.func.queue(1, reports(1, 2)[0])
        assert (yield from host.poll(1, 1, 1, 125 * US)) == reports(1, 2)

        # ---- suspend again; the device wakes the host ----
        yield from host_suspend()
        assert b.dev.suspends == 2
        t1 = sim.now
        b.bus_d.drive(1, K_FS)
        yield 900 * US
        assert b.bus_h.state == K_FS
        b.bus_h.drive(0, K_FS)                  # host takes over
        yield 4 * MS
        b.bus_d.drive(1, None)
        yield 200 * US
        assert b.bus_d.state == K_FS
        yield 15 * MS
        b.bus_h.set_hs_term(0, True)
        b.bus_h.drive(0, None)
        yield 20 * US
        host.next_sof = sim.now + 50 * US
        host.framing = True
        yield from host.idle(1 * MS)
        assert b.status()["hs"] == 1 and b.dev.resumes == 2
        b.func.queue(1, reports(1, 4)[0])
        assert (yield from host.poll(1, 1, 1, 125 * US)) == reports(1, 4)

    b.run(go(), 900 * MS)
    assert not b.phy_errors(), b.phy_errors()[:3]
    worst = max([c[2] - c[1] for c in b.contention()] or [0])
    assert worst < 100_000, b.contention()
    assert b.host.timeouts == 0
    record(worst_overlap_ns=worst / 1000, **{k: round(v, 1) for k, v in seen.items()})


@pytest.mark.parametrize("phy", ["fastest", "slowest"])
def test_hs_every_packet_type_and_length(phy, record):
    """Raw packets both ways: every PID, 0 to 1024 data bytes, worst bit stuffing,
    minimum gaps.  The sender's clock is off against the relay's by up to 1000 ppm either
    way: USB allows each end +/-500 ppm, so that is the most two ends can differ."""
    b = hs_bench(seed=77, phy=phy)
    b.sim.at(2 * MS, b.dev.plug)
    rng = b.rng
    sim = b.sim

    def go():
        host = b.host
        yield from bring_up(b)
        host.framing = False
        yield 300 * US
        b.dev._gen += 1                     # the scripted device below takes over
        b.dev.hsport.active = False
        since = sim.now
        hp = host.hsport
        dp = HsPort(sim, b.bus_d, 1)
        dp.active = True
        payloads = [b"", b"\x00", b"\xff" * 8, b"\x00" * 64, b"\xff" * 64, b"\x7e" * 33,
                    bytes(rng.getrandbits(8) for _ in range(1024)), b"\xff" * 1024,
                    bytes(range(256)) * 4, b"\x00" * 1024]
        down = [uc.token(uc.OUT, 127, 15), uc.token(uc.SETUP, 0, 0), uc.token(uc.IN, 85, 10),
                uc.token(uc.PING, 1, 1), uc.sof(0x7FF), uc.split(127, 1, 127, 1, 1, 3),
                uc.split(1, 0, 1, 0, 0, 0), uc.handshake(uc.ACK)]
        down += [uc.data(pid, p) for pid in (uc.DATA0, uc.DATA1, uc.DATA2, uc.MDATA) for p in payloads[:6]]
        down += [uc.data(uc.DATA0, p) for p in payloads[6:]]
        up = [uc.handshake(x) for x in (uc.ACK, uc.NAK, uc.STALL, uc.NYET, uc.ERR)]
        up += [uc.data(pid, p) for pid in (uc.DATA0, uc.DATA1, uc.DATA2, uc.MDATA) for p in payloads[:6]]
        up += [uc.data(uc.DATA1, p) for p in payloads[6:]]
        n = 0
        for ppm in (-1000, -500, 500, 1000):
            hp.tx_bit = int(round(HS_BIT * (1 + ppm * 1e-6)))
            dp.tx_bit = hp.tx_bit
            for raw in down:
                yield from hp.send(raw)
                yield 88 * HS_BIT           # minimum host inter-packet gap
                n += 1
            yield 300 * HS_BIT
            for raw in up:
                yield from dp.send(raw)
                yield 88 * HS_BIT
                n += 1
            yield 300 * HS_BIT
        # split-transaction shape: two host packets back to back, then the answer as soon
        # as a device may give it (8 bit times after the token reaches it)
        for i in range(40):
            yield from hp.send(uc.split(5, i & 1, 1 + (i % 7), 0, 0, 3))
            yield 88 * HS_BIT
            yield from hp.send(uc.token(uc.IN, i, i & 15))
            while True:
                ev, rx = yield ((dp.packet,), 4000 * HS_BIT)
                assert ev is not None, "token never reached the device side"
                if rx.pkt.pid == uc.IN:
                    break
            yield (8 if i % 2 == 0 else 192) * HS_BIT
            yield from dp.send(uc.data(uc.DATA0 if i & 1 else uc.MDATA, bytes([i] * (i % 9))))
            ev, rx = yield ((hp.packet,), 4000 * HS_BIT)
            assert ev is not None and rx.pkt.ok, "answer never reached the host side"
            yield 88 * HS_BIT
            n += 3
        yield 100 * US
        return n, since

    n, since = b.run(go(), 900 * MS)
    assert not b.phy_errors(), b.phy_errors()[:3]
    assert not b.bus_h.hs_collisions and not b.bus_d.hs_collisions
    st = compare_hs(b, since)
    # One split-loop IN (i=1: addr 1, ep 1) lands on the enumerated mouse's held interrupt
    # endpoint, so the device-agnostic hold correctly arms, stores the device DATA and NAKs
    # the host.  compare_hs counts that as a held poll and excludes its reply from the
    # byte-for-byte pairs, so the pass-through packet count is short by held_polls.
    assert st["packets"] == n - st["held_polls"]
    s = b.status()
    assert s["drop_down"] == 0 and s["drop_up"] == 0
    record(phy=phy, packets=n, longest_bytes=1024, clock_mismatch_ppm=1000,
           delay_down_bits=round(max(st["down_sop"]), 1), delay_up_bits=round(max(st["up_sop"]), 1))


def test_hs_phy_that_ends_reception_by_dropping_dir(record):
    b = hs_bench(seed=91, phy_kw=dict(rx_end_rxcmd=False, nxt_throttle=0.5, abort_prob=0.2))
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        yield from bring_up(b)
        sent = reports(6)
        for r in sent:
            b.func.queue(1, r)
        assert (yield from b.host.poll(1, 1, 6, 125 * US)) == sent

    b.run(go(), 600 * MS)
    finish(b, record)


def test_device_that_stops_chirping_ends_up_at_full_speed(record):
    """A misbehaving device: it chirps once (when the relay probes it) and never again.
    The host goes to high speed, the device does not.  The relay must notice, drop off
    the bus and come back as a full-speed device, not leave the two sides mismatched."""
    b = hs_bench(seed=95, dev_kw=dict(chirp_limit=1))
    sim, host = b.sim, b.host
    sim.at(2 * MS, b.dev.plug)
    out = {}

    def go():
        sp = yield from host.wait_connect()
        host.open_port(sp)
        t0 = sim.now
        try:
            yield from host.reset()
            yield from host.idle(10 * MS)
            raise AssertionError("relay stayed connected with host and device at different speeds")
        except Disconnected:
            out["dropped_after_ms"] = round((sim.now - t0) / MS, 2)
        host.framing = False
        b.bus_h.set_hs_term(0, False)
        yield 100 * US
        host.framing = True
        sp = yield from host.wait_connect()
        assert sp == "fs"
        host.open_port(sp)
        link = yield from host.reset()
        assert link == "fs" and b.dev.speed == "fs"
        info = yield from host.enumerate(1)
        check_info(info, b.func)
        b.func.queue(1, reports(1)[0])
        assert (yield from host.poll(1, 1, 1, 1 * MS)) == reports(1)

    b.run(go(), 900 * MS)
    assert not b.phy_errors() and not b.contention()
    assert b.status()["hs"] == 0 and b.status()["running"] == 1
    relay_chirps = [x for x in b.bus_h.hs_chirp_log if x[1] == 1 and x[2] == "K"]
    assert len(relay_chirps) == 1, "the relay chirped at the host again after the failure"
    record(**out)


def test_hs_corrupted_packet_is_passed_on_as_corrupted(record):
    """A packet the receiving PHY flags as bad (bit-stuff error on the wire) must come out
    of the other PHY as a bad packet too, not be repaired and not be dropped silently."""
    b = hs_bench(seed=93)
    b.sim.at(2 * MS, b.dev.plug)

    def go():
        host = b.host
        yield from bring_up(b)
        host.framing = False
        yield 300 * US
        t0 = b.sim.now
        raw = uc.data(uc.DATA0, bytes(range(40)))
        b.bus_h.hs_send(0, raw, error=True)
        yield 3000 * HS_BIT
        b.bus_h.hs_send(0, uc.token(uc.IN, 1, 1))       # and the relay carries on afterwards
        yield 3000 * HS_BIT
        return t0

    t0 = b.run(go(), 400 * MS)
    assert not b.phy_errors()
    d = [x for x in b.bus_d.hs_log if x[0] >= t0 and x[2] == 0]
    assert len(d) == 2, d
    assert d[0][4] is True, "the corrupted packet came out looking good"
    assert d[1][3] == uc.token(uc.IN, 1, 1) and d[1][4] is False
    record(forwarded_as_error=True)


@pytest.mark.parametrize("case", ["half-speed", "long-stall"])
def test_hs_running_dry_is_never_passed_off_as_a_good_packet(case, record):
    """The relay holds nothing back, so it depends on the source PHY delivering bytes at
    the wire's rate.  Here the source PHY does what a real one cannot:

      half-speed   delivers the middle of a packet at half rate, so the transmitting PHY
                   catches up and asks for a byte that is not there yet.  The relay must
                   end the packet as a transmit error, not as a short packet.
      long-stall   stops for 12 clocks in the middle.  Two clocks without a byte is how
                   the end of a packet looks, so the relay ends it there; when more bytes
                   turn up it must count the packet as cut short.

    Either way the packet is counted, the receiver never gets it as a complete good
    packet, and the next packet goes through untouched."""
    b = hs_bench(seed=97)
    b.sim.at(2 * MS, b.dev.plug)
    raw = uc.data(uc.DATA0, bytes(range(60)))
    stall = {i: 1 for i in range(10, 40)} if case == "half-speed" else {10: 12}

    def go():
        host = b.host
        yield from bring_up(b)
        host.framing = False
        yield 300 * US
        t0 = b.sim.now
        assert b.status()["drop_down"] == 0
        b.phy_h.hs_rx_stall_next = stall
        b.bus_h.hs_send(0, raw)
        yield 3000 * HS_BIT
        b.bus_h.hs_send(0, uc.token(uc.IN, 1, 1))       # and the relay carries on afterwards
        yield 3000 * HS_BIT
        return t0

    t0 = b.run(go(), 400 * MS)
    assert not b.phy_errors()
    d = [x for x in b.bus_d.hs_log if x[0] >= t0 and x[2] == 0]
    assert len(d) == 2, d
    out, flagged = d[0][3], d[0][4]
    assert out != raw, "a packet the relay could not complete came out whole"
    assert raw.startswith(out[:-1]), "the relay sent bytes that were never received"
    if case == "half-speed":
        assert flagged is True, "the relay ran dry and ended the packet as if it were complete"
    assert d[1][3] == uc.token(uc.IN, 1, 1) and d[1][4] is False
    s = b.status()
    assert s["drop_down"] == 1 and s["drop_up"] == 0, s
    record(case=case, bytes_in=len(raw), bytes_out=len(out), sent_as_error=bool(flagged), counted=1)


def test_hs_random_stalls_are_absorbed_or_counted(record):
    """The same fault, 60 times at random: the source PHY pauses for 1 to 6 clocks at one
    to three random places in a packet, or delivers a stretch of it at half rate.  Short
    pauses disappear in the bytes that are waiting for the transmitter anyway.  Whatever
    the pattern, one of two things must be true afterwards: the packet came out byte for
    byte and nothing was counted, or it did not and exactly one drop was counted."""
    import random
    rng = random.Random(2468)
    b = hs_bench(seed=53)
    b.sim.at(2 * MS, b.dev.plug)
    raw = uc.data(uc.DATA1, bytes((7 * i + 3) & 0xFF for i in range(60)))
    patterns = []
    for k in range(60):
        if k % 3 == 2:
            a = rng.randrange(0, 50)
            patterns.append({i: 1 for i in range(a, a + rng.randrange(2, 30))})
        else:
            patterns.append({rng.randrange(0, len(raw)): rng.randrange(1, 7)
                             for _ in range(rng.randrange(1, 4))})
    seen = []

    def go():
        yield from bring_up(b)
        b.host.framing = False
        yield 300 * US
        for stall in patterns:
            before = b.status()["drop_down"]
            t0 = b.sim.now
            b.phy_h.hs_rx_stall_next = stall
            b.bus_h.hs_send(0, raw)
            yield 3000 * HS_BIT
            seen.append((stall, t0, before, b.status()["drop_down"]))
        b.bus_h.hs_send(0, uc.token(uc.IN, 1, 1))
        yield 3000 * HS_BIT

    b.run(go(), 400 * MS)
    assert not b.phy_errors()
    assert b.status()["drop_up"] == 0
    kinds = {"intact": 0, "error": 0, "short": 0}
    for n, (stall, t0, before, after) in enumerate(seen):
        t1 = seen[n + 1][1] if n + 1 < len(seen) else t0 + 3000 * HS_BIT
        d = [x for x in b.bus_d.hs_log if t0 <= x[0] < t1 and x[2] == 0]
        assert len(d) == 1, (stall, d)
        out, flagged = d[0][3], d[0][4]
        if out == raw and not flagged:
            assert after == before, f"intact packet was counted as dropped: {stall}"
            kinds["intact"] += 1
        else:
            assert after == before + 1, f"damaged packet was not counted (or counted twice): {stall}"
            assert raw.startswith(out[:-1] if flagged else out), f"bytes that were never received: {stall}"
            kinds["error" if flagged else "short"] += 1
    last = [x for x in b.bus_d.hs_log if x[0] >= seen[-1][1] + 3000 * HS_BIT and x[2] == 0]
    assert len(last) == 1 and last[0][3] == uc.token(uc.IN, 1, 1) and last[0][4] is False
    assert kinds["intact"] and kinds["error"] and kinds["short"], kinds     # the test saw all three
    record(patterns=len(seen), **kinds)


def test_hs_wait_parameter(record):
    """HS_WAIT is 0 in every build.  It exists for experiments with a PHY that turns out
    to need a later transmit command: each step must add exactly one 60 MHz clock."""
    seen = {}
    for wait in (0, 3):
        b = hs_bench(seed=11, params=dict(HSFAST, HS_WAIT=wait))
        b.sim.at(3 * MS, b.dev.plug)

        def go():
            yield from bring_up(b)
            sent = reports(8)
            for r in sent:
                b.func.queue(1, r)
            assert (yield from b.host.poll(1, 1, 8, 125 * US)) == sent

        b.run(go(), 600 * MS)
        st = compare_hs(b)
        assert b.host.timeouts == 0 and not b.phy_errors()
        assert b.status()["drop_down"] == 0 and b.status()["drop_up"] == 0
        seen[wait] = (max(st["down_sop"]), max(st["up_sop"]))
    clock = T60 / HS_BIT
    for i in (0, 1):
        assert abs(seen[3][i] - seen[0][i] - 3 * clock) < 0.05, seen
    record(delay_down_bits_wait0=round(seen[0][0], 1), delay_down_bits_wait3=round(seen[3][0], 1),
           added_per_step_bits=round((seen[3][0] - seen[0][0]) / 3, 2))


@pytest.mark.slow
def test_hs_real_world_timing(record):
    """Nothing shortened: relay with its 100 ms attach debounce and 10 ms PHY start-up,
    host with 100 ms debounce, 50 ms root-port resets and 10 ms recovery."""
    b = hs_bench(seed=7, params=REAL,
                 host_kw=dict(t_debounce=100 * MS, t_reset=50 * MS, t_recovery=10 * MS))
    b.sim.at(15 * MS, b.dev.plug)
    marks = {}

    def go():
        sp = yield from b.host.wait_connect()
        marks["plug_to_host_connect_ms"] = (b.sim.now - 15 * MS) / MS
        b.host.open_port(sp)
        link = yield from b.host.reset()
        assert link == "hs"
        info = yield from b.host.enumerate(1)
        check_info(info, b.func)
        marks["plug_to_enumerated_ms"] = (b.sim.now - 15 * MS) / MS
        sent = reports(10)
        for r in sent:
            b.func.queue(1, r)
        assert (yield from b.host.poll(1, 1, 10, 125 * US)) == sent

    b.run(go(), 3000 * MS)
    finish(b, record, **{k: round(v, 1) for k, v in marks.items()})
