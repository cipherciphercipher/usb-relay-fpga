"""Report parser tests (rtl/usb_parser.v).

The parser listens to every packet crossing the relay and keeps the reports of mouse
and keyboard interfaces.  Each test runs the whole relay with the parser inside it and
checks:

  - the parser's endpoint table was worked out from the enumeration traffic: which
    device address and endpoint is a mouse, which a keyboard, and that it is configured
  - the parser latched exactly the reports the host accepted, in order: none missing,
    none twice (retries after a lost ACK), none corrupted (bad CRC)
  - the relay itself still passes every packet unchanged and on time (the same checks
    as test_fsls.py / test_hs.py), so listening costs the pass-through nothing

Speeds: low (1.5 Mb/s), full (12 Mb/s), high (480 Mb/s), and full/low-speed devices
behind a high-speed hub (split transactions).
"""

import struct

import pytest

import usbcodec as uc
from bench import Bench, MS, US
from usbdev import (UsbFunction, device_desc, config_desc, hid_interface, make_mouse,
                    make_composite, mouse_report, KBD_REPORT_DESC)
from usbhub import Node
import test_fsls
import test_hs
import test_hub

KIND = {1: "kbd", 2: "mouse", 3: "other"}


def make_keyboard(low_speed=False, name="keyboard"):
    dd = device_desc(bcd_usb=0x0110 if low_speed else 0x0200, mps0=8, pid=0x0003)
    cd = config_desc([hid_interface(0, 0x81, len(KBD_REPORT_DESC), 1, mps=8,
                                    interval=10 if low_speed else 1)])
    f = UsbFunction(name, dd, cd, ("Sim", "Sim Keyboard"), {0: KBD_REPORT_DESC})
    f.add_in_ep(1)
    return f


def kbd_reports(n, salt=0):
    return [bytes([(i + salt) & 0x0F, 0, 4 + (i % 20), 5 + (i % 7), 0, 0, 0, 0]) for i in range(n)]


def mouse_reports(n, salt=0):
    return [mouse_report((i + salt) & 7, i * 5 - 30 + salt, 90 - i * 3, (i % 3) - 1) for i in range(n)]


class ParserTap:
    """Reads the parser's outputs (tb_wrap.parser_out) at every 60 MHz clock and keeps
    every report it latches."""

    def __init__(self, b):
        self.dut = b.sim.dut
        self.lo = self.dut.obj("parser_out").curr
        self.last = 0
        self.mouse = []
        self.kbd = []
        self.missed = 0
        b.sim.clk60_fns.append(self._tick)

    def read(self):
        v = self.dut.peek("parser_out")
        st = (v >> 494) & ((1 << 40) - 1)
        m = (v >> 534) & ((1 << 54) - 1)
        k = (v >> 588) & ((1 << 48) - 1)
        pan = v >> 636
        klayout = dict(known=k & 1, id=(k >> 1) & 0xFF, mod_ok=(k >> 9) & 1, mod_off=(k >> 10) & 63,
                       keys_off=(k >> 16) & 63, n_keys=(k >> 22) & 15, bm_off=(k >> 26) & 63,
                       bm_first=(k >> 32) & 0xFF, bm_n=(k >> 40) & 0xFF)
        layout = dict(known=m & 1, id=(m >> 1) & 0xFF, btn_off=(m >> 9) & 63, btn_n=(m >> 15) & 31,
                      x_off=(m >> 20) & 63, x_w=(m >> 26) & 31, y_off=(m >> 31) & 63,
                      y_w=(m >> 37) & 31, wh_off=(m >> 42) & 63, wh_w=(m >> 48) & 31,
                      unsup=(m >> 53) & 1)
        tab = v >> 302
        entries = []
        for i in range(8):
            e = (tab >> (24 * i)) & 0xFFFFFF
            if e >> 23:
                entries.append(dict(cfg=(e >> 22) & 1, kind=KIND.get((e >> 20) & 3, "?"),
                                    addr=(e >> 13) & 0x7F, ep=(e >> 9) & 0xF, iface=e & 0xFF,
                                    mp8=(e >> 8) & 1))
        return dict(mouse_cnt=v & 0xFFFF, kbd_cnt=(v >> 16) & 0xFFFF,
                    mouse_len=(v >> 32) & 0x7F, kbd_len=(v >> 39) & 0x7F,
                    mouse=((v >> 46) & ((1 << 128) - 1)).to_bytes(16, "little"),
                    kbd=((v >> 174) & ((1 << 128) - 1)).to_bytes(16, "little"),
                    table=entries, layout=layout, klayout=klayout,
                    pan=dict(ok=pan & 1, off=(pan >> 1) & 63), pkts=st & 0xFFFF, bad=(st >> 16) & 0xFF,
                    repeats=(st >> 24) & 0xFF, naks=(st >> 32) & 0x7F, ovf=(st >> 39) & 1)

    def _tick(self):
        lo = self.lo[0]
        if lo == self.last:
            return
        r = self.read()
        dm = (r["mouse_cnt"] - (self.last & 0xFFFF)) & 0xFFFF
        dk = (r["kbd_cnt"] - (self.last >> 16)) & 0xFFFF
        if dm:
            self.mouse.append(r["mouse"][:r["mouse_len"]])
            self.missed += dm - 1
        if dk:
            self.kbd.append(r["kbd"][:r["kbd_len"]])
            self.missed += dk - 1
        self.last = lo

    def table(self):
        return sorted((e["addr"], e["ep"], e["kind"], e["cfg"], e["iface"]) for e in self.read()["table"])


def bench_for(speed, func, seed):
    if speed == "hs":
        return test_hs.hs_bench(seed=seed, func=func)
    return Bench(low_speed=speed == "ls", seed=seed, func=func,
                 dev_kw=dict(hs_capable=False))


def bring_up(b, speed):
    if speed == "hs":
        return (yield from test_hs.bring_up(b))
    return (yield from test_fsls.bring_up(b))


def poll_gap(speed):
    return {"ls": 2 * MS, "fs": 1 * MS, "hs": 125 * US}[speed]


def finish_relay(b, speed, record, **extra):
    """The relay's own checks: every packet passed on unchanged and on time."""
    if speed == "hs":
        test_hs.finish(b, record, **extra)
    else:
        test_fsls.finish(b, record, **extra)


def corrupt_sends(port, which, nth):
    """Wrap a LinePort / HsPort so that the nth packet of a kind is sent damaged:
    which = 'data' flips a payload bit of a data packet (so its CRC is wrong), 'ack' sends a broken PID."""
    orig = port.send
    seen = [0]

    def send(raw, *a, **kw):
        if which == "data" and (raw[0] & 0xF) in (uc.DATA0, uc.DATA1) and len(raw) > 3:
            seen[0] += 1
            if seen[0] == nth:
                raw = raw[:1] + bytes([raw[1] ^ 0x10]) + raw[2:]     # data byte, CRC kept
        if which == "ack" and raw == uc.handshake(uc.ACK):
            seen[0] += 1
            if seen[0] == nth:
                raw = bytes([0x00])
        return (yield from orig(raw, *a, **kw))

    port.send = send
    return seen


# ---- one mouse, one keyboard, each speed ---------------------------------------------

SPEEDS = ["ls", "fs", "hs"]


@pytest.mark.parametrize("speed", SPEEDS)
def test_parser_mouse(speed, record):
    """Mouse enumerates; the parser finds its endpoint from the descriptors and keeps
    every report, while the relay passes everything through as before."""
    func = make_mouse(speed == "ls", hs_capable=speed == "hs", mps0=64 if speed == "hs" else 8)
    b = bench_for(speed, func, seed=21)
    tap = ParserTap(b)
    b.sim.at(3 * MS, b.dev.plug)
    n = 10 if speed == "ls" else 30
    sent = mouse_reports(n)

    def go():
        yield from bring_up(b, speed)
        assert tap.table() == [(1, 1, "mouse", 1, 0)], tap.table()
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, n, poll_gap(speed))
        assert got == sent

    b.run(go(), 800 * MS)
    r = tap.read()
    assert tap.mouse == sent, (tap.mouse[:3], sent[:3])
    assert tap.kbd == [] and tap.missed == 0
    assert r["bad"] == 0 and r["repeats"] == 0 and r["ovf"] == 0, r
    # the layout read from the mouse's report descriptor: 5 buttons, 16-bit X and Y,
    # 8-bit wheel, no report ID
    assert r["layout"] == dict(known=1, id=0, btn_off=0, btn_n=5, x_off=1, x_w=16, y_off=3,
                               y_w=16, wh_off=5, wh_w=8, unsup=0), r["layout"]
    finish_relay(b, speed, record, parser_reports=len(tap.mouse), parser_packets=r["pkts"])


@pytest.mark.parametrize("speed", SPEEDS)
def test_parser_keyboard(speed, record):
    func = make_keyboard(speed == "ls")
    b = bench_for(speed, func, seed=22)
    tap = ParserTap(b)
    b.sim.at(3 * MS, b.dev.plug)
    n = 10 if speed == "ls" else 30
    sent = kbd_reports(n)

    def go():
        yield from bring_up(b, speed)
        assert tap.table() == [(1, 1, "kbd", 1, 0)], tap.table()
        # the layout read from its report descriptor: modifier byte, 6-key array, no bitmap
        k = tap.read()["klayout"]
        assert k == dict(known=1, id=0, mod_ok=1, mod_off=0, keys_off=2, n_keys=6, bm_off=0,
                         bm_first=0, bm_n=0), k
        assert tap.read()["layout"]["known"] == 0
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, n, poll_gap(speed))
        assert got == sent

    b.run(go(), 800 * MS)
    r = tap.read()
    assert tap.kbd == sent and tap.mouse == [] and tap.missed == 0
    assert r["bad"] == 0 and r["repeats"] == 0, r
    finish_relay(b, speed, record, parser_reports=len(tap.kbd), parser_packets=r["pkts"])


@pytest.mark.parametrize("speed", ["fs", "hs"])
def test_parser_composite_keyboard_and_mice(speed, record):
    """One device, three HID interfaces: boot keyboard (endpoint 1), boot mouse (2) and a
    non-boot interface (3) that is a mouse only according to its HID report descriptor.
    Endpoint 0 packets are 64 bytes, so descriptors arrive in long packets."""
    func = make_composite()
    b = bench_for(speed, func, seed=23)
    tap = ParserTap(b)
    b.sim.at(3 * MS, b.dev.plug)
    keys = kbd_reports(8)
    m2 = mouse_reports(8)
    m3 = [bytes([0xA0 + i]) + r[1:] for i, r in enumerate(mouse_reports(8, 3))]

    def go():
        yield from bring_up(b, speed)
        assert tap.table() == [(1, 1, "kbd", 1, 0), (1, 2, "mouse", 1, 1), (1, 3, "mouse", 1, 2)], tap.table()
        for k, a, c in zip(keys, m2, m3):
            b.func.queue(1, k)
            b.func.queue(2, a)
            b.func.queue(3, c)
            for ep, want in ((1, k), (2, a), (3, c)):
                got = yield from b.host.poll(1, ep, 1, poll_gap(speed))
                assert got == [want]

    b.run(go(), 800 * MS)
    r = tap.read()
    assert tap.kbd == keys
    assert tap.mouse == [x for pair in zip(m2, m3) for x in pair]
    assert tap.missed == 0 and r["bad"] == 0 and r["repeats"] == 0, r
    finish_relay(b, speed, record, parser_reports=len(tap.kbd) + len(tap.mouse))


# ---- bad CRC, lost ACK, NAKs ---------------------------------------------------------

@pytest.mark.parametrize("speed", SPEEDS)
def test_parser_bad_crc_lost_ack_and_naks(speed, record):
    """The mouse NAKs twice before every report.  Report 3 is sent with a bad CRC: the
    host ignores it and the mouse sends it again.  The host's ACK of report 6 is
    damaged: the mouse sends report 6 again with the same data toggle, and the host
    takes it as a repeat.  The parser must keep each report exactly once."""
    func = make_mouse(speed == "ls", hs_capable=speed == "hs", mps0=64 if speed == "hs" else 8)
    b = bench_for(speed, func, seed=24)
    tap = ParserTap(b)
    b.sim.at(3 * MS, b.dev.plug)
    n = 10
    sent = mouse_reports(n, 7)

    def go():
        yield from bring_up(b, speed)
        b.func.int_naks = 2
        corrupt_sends(b.dev.hsport if speed == "hs" else b.dev.port, "data", 3)
        corrupt_sends(b.host.hsport if speed == "hs" else b.host.fsport, "ack", 6)
        for r in sent:
            b.func.queue(1, r)
        got = yield from b.host.poll(1, 1, n, poll_gap(speed))
        assert got == sent

    b.run(go(), 800 * MS)
    r = tap.read()
    if speed == "hs":
        # The HS hold sits between host and device and absorbs the error dynamics this test
        # drives at the wire.  A bad-CRC device report is never stored or forwarded, so the
        # host never sees a bad CRC (the relay regenerates a fresh one); and the damaged
        # host ACK is answered relay-side, so the device is never asked to retransmit and
        # makes no repeat.  Only the bad-CRC report (#3) causes a device retry.  The parser
        # taps the raw PHY lines, so it still sees both corrupted packets (r["bad"]==2) and
        # keeps every report exactly once.
        assert b.host.crc_errors == 0
        assert b.func.stats["retry"] == 1               # only the bad-CRC report retried
    else:
        assert b.host.crc_errors == 1                   # the damaged report
        assert b.func.stats["retry"] == 2               # damaged report + lost ACK
    assert tap.mouse == sent, [x.hex() for x in tap.mouse]
    assert tap.missed == 0
    assert r["bad"] == 2, r                             # bad data CRC, bad ACK PID
    assert r["repeats"] == (0 if speed == "hs" else 1), r
    assert r["naks"] >= 2 * n, r
    record(speed=speed, parser_reports=len(tap.mouse), parser_bad=r["bad"],
           parser_repeats=r["repeats"], parser_naks=r["naks"])


# ---- behind a hub ----------------------------------------------------------------------

@pytest.mark.parametrize("root", ["hs", "fs"])
def test_parser_behind_hub(root, record):
    """A hub behind the relay with a full-speed mouse, a keyboard and a high-speed mouse.
    With a high-speed root the full/low-speed devices are reached through split
    transactions (the keyboard is low speed); with a full-speed root everything is
    full speed (a low-speed device would need PRE, which the parser does not decode)."""
    farm = test_hub.Farm()
    b = test_hub.make_bench(root, farm, seed=25)
    tap = ParserTap(b)
    t = b.dev
    fsm = farm.mk("fs")
    kb = Node(make_keyboard(root == "hs", name="kbd-x"), "ls" if root == "hs" else "fs")
    kb.kind = "kbd"
    t.plug(b.root, 1, fsm)
    t.plug(b.root, 2, kb)
    if root == "hs":
        t.plug(b.root, 3, farm.mk("hs"))
    b.sim.at(2 * MS, t.plug)
    want_m, want_k = [], []

    def go():
        hd = yield from test_hub.bring_up(b)
        nodes = test_hub.verify(b, hd)
        devs = [n for n in nodes if not n.is_hub]
        exp = sorted((n.func.addr, 1, "kbd" if n is kb else "mouse", 1, 0) for n in devs)
        assert tap.table() == exp, (tap.table(), exp)
        for salt in range(3):
            for n in devs:
                rec = hd.devs[n.func.addr]
                if n is kb:
                    rep = kbd_reports(1, salt + n.func.addr)[0]
                    want_k.append(rep)
                else:
                    rep = mouse_reports(1, salt + n.func.addr)[0]
                    want_m.append(rep)
                n.func.queue(1, rep)
                got = yield from b.host.poll(rec["target"], 1, 1, 0, max_polls=60)
                assert got == [rep]
        return hd

    hd = b.run(go(), 3000 * MS)
    r = tap.read()
    assert tap.mouse == want_m and tap.kbd == want_k
    assert tap.missed == 0 and r["bad"] == 0 and r["repeats"] == 0, r
    test_hub.finish(b, hd, record, parser_reports=len(want_m) + len(want_k))
    if root == "hs":
        assert hd.stats["ssplit"] > 10 and hd.stats["csplit"] > 10


@pytest.mark.parametrize("mps,small", [(4, 1), (8, 1), (9, 0), (16, 0), (64, 0), (256, 0), (1024, 0)])
def test_parser_notes_endpoints_with_small_packets(mps, small):
    """The endpoint table says whether wMaxPacketSize is 8 bytes or less (hid_hold uses it
    to answer for a first report before it has seen one)."""
    dd = device_desc(bcd_usb=0x0200, mps0=64, pid=0x0003)
    cd = config_desc([hid_interface(0, 0x81, len(KBD_REPORT_DESC), 1, mps=mps, interval=1)])
    func = UsbFunction("kbd-mps", dd, cd, ("Sim", "Sim Keyboard"), {0: KBD_REPORT_DESC})
    func.add_in_ep(1)
    func.hs_capable = True
    b = bench_for("hs", func, seed=23)
    tap = ParserTap(b)
    b.sim.at(3 * MS, b.dev.plug)

    def go():
        yield from bring_up(b, "hs")

    b.run(go(), 400 * MS)
    t = tap.read()["table"]
    assert [(e["addr"], e["ep"], e["mp8"]) for e in t] == [(1, 1, small)], t
