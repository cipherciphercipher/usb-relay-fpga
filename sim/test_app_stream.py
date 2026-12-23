"""The app0 lane in the FPGA (rtl/app_stream.v, inside rtl/ctrl_link.v).

Two levels.  First the control link on its own: serial bits in and out, with the
relay's side (reports going by, endpoint table, layout) driven by hand.  Then the whole
thing: the relay core with a host and a mouse on it, and the control link beside it,
clocked together; what the stream says is compared with what the host really got.
"""

import struct

from app_bridge import (crc8, frame, T_HELLO, T_EPTABLE, T_LAYOUT, T_CONFIG, T_REPORT, T_ADD,
                        T_COUNTERS, T_GET, T_STREAM, T_SET)
from unit_sim import Unit

BIT = 15                                # 60 MHz / 4 Mbaud
FILES = ["rtl/uart_link.v", "rtl/km_cmd.v", "rtl/curve_render.v", "rtl/app_stream.v",
         "rtl/ctrl_link.v", "sim/tb_ctrl.v"]


def crc16(data):
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


def medius(kind, seq, payload):
    body = bytes([kind, seq]) + struct.pack("<H", len(payload)) + payload
    return b"\xA5" + body + struct.pack("<H", crc16(body))


def split(data):
    """Bytes from the FPGA -> (app0 frames [(type, payload)], everything else)."""
    frames, rest, i = [], bytearray(), 0
    while i < len(data):
        if data[i] == 0xA5 and i + 1 < len(data) and data[i + 1] == 0x5A:
            n = data[i + 3]
            body = data[i + 2:i + 4 + n]
            assert len(body) == 2 + n and i + 4 + n < len(data), "frame cut short"
            assert crc8(body) == data[i + 4 + n], "frame CRC"
            frames.append((data[i + 2], bytes(data[i + 4:i + 4 + n])))
            i += 5 + n
        elif data[i] == 0xA5:               # a Medius frame of km_cmd's: kept whole
            n = data[i + 3] | (data[i + 4] << 8)
            rest += data[i:i + 7 + n]
            i += 7 + n
        else:
            rest.append(data[i])
            i += 1
    return frames, bytes(rest)


def entry(addr, ep, kind, configured=1):
    return (1 << 23) | (configured << 22) | (kind << 20) | (addr << 13) | (ep << 9)


def mouse_map(rid, btn, x, y, wh):
    """Each field (byte offset, width in bits), as hid_desc.v gives them."""
    v = 1 | (rid << 1)
    for sh, (off, w) in zip((9, 20, 31, 42), (btn, x, y, wh)):
        v |= (off << sh) | (w << (sh + 6))
    return v


class Ctrl:
    """tb_ctrl: the control link with its serial pins.  tb_ctrl_text is the same built
    without the Medius binary format."""

    def __init__(self, top="tb_ctrl"):
        self.u = Unit(top, FILES,
                      ("uart_rx", "dev_attached", "a_stat", "ep_table", "hs", "tap", "mouse_map",
                       "stats"), ("rst",), ("uart_tx", "a_cmd"))
        u = self.u
        for n, v in (("uart_rx", 1), ("dev_attached", 1), ("a_stat", 0), ("ep_table", 0),
                     ("hs", 0), ("tap", 0), ("mouse_map", 0), ("stats", 0)):
            u.set(n, v)
        for _ in range(4):
            u.clock(rst=1)
        self.rxq = []                   # serial levels still to drive, one per clock
        self.out = bytearray()          # bytes decoded from uart_tx
        self.ev = []                    # a_cmd movement events
        self.n = 0                      # clocks
        self._t = None                  # clock the start bit began at
        self._tx = u.o["uart_tx"]
        self._acmd = u.o["a_cmd"]
        self._rx = u.o["uart_rx"]
        self._tap = u.o["tap"]
        self._bits = []

    def clock(self, tap=0):
        u = self.u
        self._rx.next[0] = self.rxq.pop(0) if self.rxq else 1
        self._tap.next[0] = tap & 0xFFFFFFFF
        self._tap.next[1] = (tap >> 32) & 0xFFFFFFFF
        self._tap.next[2] = tap >> 64
        v = self._acmd.curr[0]
        if v & 1:
            v |= self._acmd.curr[1] << 32
            x, y = (v >> 4) & 0xFFFF, (v >> 20) & 0xFFFF
            self.ev.append(((v >> 1) & 3, x - 65536 if x & 0x8000 else x,
                            y - 65536 if y & 0x8000 else y))
        u.clock()
        self.n += 1
        # serial bytes out: sample each bit in its middle
        tx = self._tx.curr[0]
        if self._t is None:
            if tx == 0:
                self._t = self.n
                self._bits = []
        else:
            d = self.n - self._t
            if d % BIT == BIT // 2 and d > BIT:
                self._bits.append(tx)
                if len(self._bits) == 9:
                    assert tx == 1, "stop bit"
                    self.out.append(sum(b << k for k, b in enumerate(self._bits[:8])))
                    self._t = None

    def a_cmd(self):
        return self.u.get("a_cmd")

    def send(self, data):
        for byte in data:
            for bit in [0] + [(byte >> i) & 1 for i in range(8)] + [1]:
                self.rxq += [bit] * BIT

    def run(self, clocks):
        for _ in range(clocks):
            self.clock()

    def drain(self, quiet=4000):
        """Run until nothing is being sent or received any more; return what came."""
        last, idle = len(self.out), 0
        while idle < quiet or self.rxq:
            self.clock()
            if len(self.out) != last or self._t is not None:
                last, idle = len(self.out), 0
            else:
                idle += 1
        data, self.out = bytes(self.out), bytearray()
        return split(data)

    def ask(self, what):
        """GET; the frames of that type that came back."""
        self.send(frame(T_GET, bytes([what])))
        fr, _ = self.drain()
        return [p for t, p in fr if t == what]

    def set(self, key, value):
        self.send(frame(T_SET, struct.pack("<BI", key, value)))
        return self.drain()

    # ---- the relay's side, by hand
    def fs_report(self, slot, kind, data, ok=True, gap=40):
        base = (kind << 76) | (slot << 78)
        for i, b in enumerate(data):
            self.clock(base | (1 << 61) | (b << 62) | (min(i, 63) << 70))
            self.run(gap)
        self.clock(base | (1 << 81) | (int(ok) << 82))

    def hs_report(self, slot, data, ack=True, add=None, synth=False, gap=1):
        """data: payload and its two CRC bytes.  add: (dx, dy, wheel, buttons)."""
        self.clock(1 | (slot << 2))
        for b in data:
            self.run(gap)
            self.clock((1 << 1) | (b << 53))
        self.run(6)
        if ack:
            v = 1 << 5
            if add is not None:
                dx, dy, wh, btn = add
                v |= (1 << 6) | (int(synth) << 7) | ((dx & 0xFFFF) << 8) | ((dy & 0xFFFF) << 24) \
                     | ((wh & 0xFF) << 40) | (btn << 48)
            self.clock(v)


def reports(frames):
    """REPORT frames -> [(slot, kind, seq, t_us, bytes)]."""
    out = []
    for t, p in frames:
        if t == T_REPORT:
            out.append(struct.unpack("<BBHI", p[:8]) + (p[8:],))
    return out


def test_hello_table_layout_settings_counters(record):
    c = Ctrl()
    fr, text = c.drain()
    assert (T_HELLO, struct.pack("<BHI", 1, 1, 1)) in fr and text == b""

    # two mice and a keyboard in the endpoint table, with a gap
    tab = entry(3, 1, 2) | (entry(3, 2, 1) << 24) | (entry(5, 1, 2, configured=0) << (24 * 4))
    c.u.set("ep_table", tab)
    c.u.set("mouse_map", mouse_map(0, (0, 5), (1, 16), (3, 16), (5, 8)))
    c.u.set("stats", 1234 | (7 << 16) | (9 << 24) | (33 << 32))
    fr, _ = c.drain()
    gens = [struct.unpack("<BHI", p)[2] for t, p in fr if t == T_HELLO]
    assert gens and gens[-1] > 1, "a changed table is a new generation"

    assert c.ask(T_EPTABLE) == [bytes([3, 0, 3, 1, 2, 1, 1, 3, 2, 1, 1, 4, 5, 1, 2, 0])]
    lay = c.ask(T_LAYOUT)
    one = struct.pack("<HBHBHBHB", 0, 5, 8, 16, 24, 16, 40, 8) + b"\x00"  # + report-id byte
    assert lay == [bytes([0]) + one, bytes([4]) + one, b""], "one per mouse, then an empty one"
    cfg = c.ask(T_CONFIG)
    assert cfg == [b"".join(struct.pack("<BI", k, v) for k, v in ((1, 0), (2, 1), (3, 16383), (4, 8)))]
    cnt = c.ask(T_COUNTERS)
    assert cnt == [struct.pack("<HBBBBH", 1234, 7, 9, 33, 0, 0)]
    record(frames_checked=5)


def test_layout_of_a_packed_12_bit_mouse(record):
    """12-bit X and Y packed into three bytes: X starts on its byte, Y four bits into the
    next one.  The PC side reads both fields by bit offset and width."""
    c = Ctrl()
    c.drain()
    c.u.set("ep_table", entry(3, 1, 2))
    c.u.set("mouse_map", mouse_map(0, (0, 8), (1, 12), (2, 12), (4, 8)))
    c.drain()
    assert c.ask(T_LAYOUT) == [bytes([0]) + struct.pack("<HBHBHBHB", 0, 8, 8, 12, 20, 12, 32, 8) + b"\x00", b""]
    # with a report ID in front, everything is a byte later
    c.u.set("mouse_map", mouse_map(3, (1, 8), (2, 12), (3, 12), (5, 8)))
    assert c.ask(T_LAYOUT) == [bytes([0]) + struct.pack("<HBHBHBHB", 8, 8, 16, 12, 28, 12, 40, 8) + b"\x03", b""]
    record(frames_checked=2)


def test_settings_change_what_the_relay_does(record):
    c = Ctrl()
    c.drain()
    g0 = struct.unpack("<BHI", c.ask(T_HELLO)[-1])[2]

    # a frame with a bad CRC changes nothing
    bad = bytearray(frame(T_SET, struct.pack("<BI", 3, 30)))
    bad[-1] ^= 0x10
    c.send(bytes(bad))
    c.drain()
    assert (c.a_cmd() >> 87) == 0

    fr, _ = c.set(3, 30)                                # at most 30 counts per report
    assert (c.a_cmd() >> 87) == 16383 - 30
    assert [struct.unpack("<BHI", p)[2] for t, p in fr if t == T_HELLO][0] == g0 + 1
    c.set(4, 3)                                         # mouse: endpoint-table entry 3
    assert (c.a_cmd() >> 79) & 15 == 8 | 3
    c.set(4, 8)                                         # back to "the first one"
    assert (c.a_cmd() >> 79) & 15 == 0
    c.u.set("ep_table", entry(2, 1, 2) << (24 * 5))
    c.send(b"km.use_mouse(5)")                          # the same choice by command
    c.drain()
    cfg = dict(struct.unpack_from("<BI", c.ask(T_CONFIG)[0], 5 * i) for i in range(4))
    assert cfg == {1: 0, 2: 1, 3: 30, 4: 5}

    # adding input off: the command is answered as usual and nothing reaches the relay
    c.ev = []
    c.send(b"km.move(4,5)")
    _, text = c.drain()
    assert c.ev == [(0, 4, 5)] and text == b"km.move(4,5)\r\n>>> "
    c.set(2, 0)
    c.ev = []
    c.send(b"km.move(4,5)km.left(1)")
    _, text = c.drain()
    assert c.ev == [] and (c.a_cmd() >> 36) & 31 == 0 and text.count(b">>> ") == 2
    c.set(2, 1)
    assert (c.a_cmd() >> 36) & 31 == 1, "the held button comes back with the setting"
    record(settings=4)


def test_frames_and_commands_share_the_port(record):
    c = Ctrl()
    c.drain()
    mv = medius(0x01, 7, struct.pack("<BhhB", 0, -9, 12, 1))
    c.send(b"km.move(1,2)" + frame(T_GET, bytes([T_CONFIG])) + b"km.wheel(3)" + mv
           + frame(T_GET, bytes([T_COUNTERS])) + b"km.move(-1,-2)")
    fr, text = c.drain()
    assert c.ev == [(0, 1, 2), (1, 3, 0), (0, -9, 12), (0, -1, -2)]
    kinds = [t for t, _ in fr if t != T_HELLO]
    assert kinds == [T_CONFIG, T_COUNTERS]
    assert text.startswith(b"km.move(1,2)\r\n>>> km.wheel(3)\r\n>>> ")
    assert text.endswith(b"km.move(-1,-2)\r\n>>> ")
    assert b"\xA5" in text, "km_cmd's own Medius answer is still there"

    # an A5 that is not followed by 5A is km_cmd's, A5 included; one inside a Medius
    # frame's payload is left alone even when 5A follows it
    c.ev = []
    c.send(medius(0x01, 8, struct.pack("<BhhB", 0, 0x5AA5, 0x5AA5, 1)))
    fr, _ = c.drain()
    assert [e for e in c.ev if e[0] == 0] == [(0, 0x5AA5, 0x5AA5)]
    record(mixed_frames=4)


def test_reports_at_full_speed(record):
    c = Ctrl()
    c.drain()
    c.fs_report(2, 2, b"\x01\x02\x03\x04")
    fr, _ = c.drain()
    assert reports(fr) == [], "the stream is off until asked for"

    c.send(frame(T_STREAM, b"\x01"))
    c.drain()
    t0 = c.n
    c.fs_report(2, 2, b"\x01\x02\x03\x04")
    c.fs_report(2, 2, b"\xEE\xEE\xEE\xEE", ok=False)        # bad CRC or a repeat
    c.run(3000)
    t1 = c.n
    c.fs_report(0, 1, bytes(range(8)))
    c.fs_report(2, 2, b"")                                  # no bytes: nothing to keep
    fr, _ = c.drain()
    r = reports(fr)
    assert [(x[0], x[1], x[2], x[4]) for x in r] == [(2, 2, 0, b"\x01\x02\x03\x04"),
                                                     (0, 1, 1, bytes(range(8)))]
    assert abs(r[0][3] - t0 // 2) < 20 and abs(r[1][3] - t1 // 2) < 20, "time in microseconds"
    assert not any(t == T_ADD for t, _ in fr)

    c.send(frame(T_STREAM, b"\x00"))
    c.drain()
    c.fs_report(2, 2, b"\x09\x09")
    assert reports(c.drain()[0]) == []
    record(reports=2)


def test_reports_at_high_speed(record):
    c = Ctrl()
    c.u.set("hs", 1)
    c.u.set("ep_table", entry(1, 1, 2) | (entry(1, 2, 1) << 24))
    c.set(1, 1)
    c.hs_report(0, b"\x00\x05\x00\xFB\xFF\x00" + b"\xC1\xC2")                 # as the mouse sent it
    c.hs_report(0, b"\x00\x09\x00\x09\x00\x00" + b"\xC1\xC2", ack=False)      # host did not take it
    c.hs_report(0, b"\x01\x0F\x00\x00\x00\x02" + b"\xC1\xC2", add=(10, -3, 2, 1))
    c.hs_report(1, bytes(8) + b"\xC1\xC2")                                    # the keyboard
    c.hs_report(0, b"\x01\x04\x00\x00\x00\x00" + b"\xC1\xC2", add=(4, 0, 0, 1), synth=True)
    c.hs_report(0, b"\xC1\xC2")                                               # zero length
    fr, _ = c.drain()
    fr = [f for f in fr if f[0] in (T_ADD, T_REPORT)]
    want = [
        (T_REPORT, 0, 2, 0, b"\x00\x05\x00\xFB\xFF\x00"),
        (T_ADD, struct.pack("<HhhbBB", 1, 10, -3, 2, 1, 0)),
        (T_REPORT, 0, 2, 1, b"\x01\x0F\x00\x00\x00\x02"),
        (T_REPORT, 1, 1, 2, bytes(8)),
        (T_ADD, struct.pack("<HhhbBB", 3, 4, 0, 0, 1, 1)),
        (T_REPORT, 0, 2, 3, b"\x01\x04\x00\x00\x00\x00"),
        (T_REPORT, 0, 2, 4, b""),
    ]
    got = []
    for t, p in fr:
        if t == T_ADD:
            got.append((t, p))
        else:
            slot, kind, seq, _ = struct.unpack("<BBHI", p[:8])
            got.append((t, slot, kind, seq, p[8:]))
    assert got == want
    record(reports=5, with_added_input=2)


def test_more_reports_than_the_port_can_carry(record):
    """A report every 198 clocks, about 300,000 a second, is far more than 4 Mbaud
    carries.  What does not fit is dropped whole and counted; what arrives is whole and
    in order."""
    c = Ctrl()
    c.u.set("hs", 1)
    c.u.set("ep_table", entry(1, 1, 2))
    c.set(1, 1)
    sent = 300                          # the drop counter is 8 bits and stops at 255
    for i in range(sent):
        c.hs_report(0, struct.pack("<HHHH", i, i, i, i) + b"\xC1\xC2", gap=0)
        c.run(180)
    fr, _ = c.drain()
    r = reports(fr)
    assert [x[2] for x in r] == list(range(len(r))), "numbered without a gap"
    ids = [struct.unpack("<HHHH", x[4]) for x in r]
    assert all(len(set(v)) == 1 for v in ids), "every report whole"
    assert [v[0] for v in ids] == sorted(v[0] for v in ids)
    dropped = c.ask(T_COUNTERS)[0][5]
    assert 0 < dropped and len(r) + dropped == sent, (len(r), dropped)

    # and it recovers: the next report goes through
    c.hs_report(0, b"\x11\x22" + b"\xC1\xC2")
    assert [x[4] for x in reports(c.drain()[0])] == [b"\x11\x22"]
    record(sent=sent, arrived=len(r), dropped=dropped)


def test_8000_reports_a_second_fit_through_4_mbaud(record):
    """An 8 kHz mouse: a report every 125 us, which is 7500 clocks.  Every report has
    input added, the most bytes a report can cost on the port (a REPORT and an ADD).
    At 4 Mbaud all of them arrive, in order, and none is dropped."""
    c = Ctrl()
    c.u.set("hs", 1)
    c.u.set("ep_table", entry(1, 1, 2))
    c.set(1, 1)
    sent = 200
    for i in range(sent):
        t0 = c.n
        c.hs_report(0, struct.pack("<BhhB", 0, i, -i, 0) + b"\xC1\xC2", add=(i, -i, 0, 0))
        c.run(7500 - (c.n - t0))
    fr, _ = c.drain()
    r = reports(fr)
    adds = [struct.unpack("<HhhbBB", p) for t, p in fr if t == T_ADD]
    assert [x[2] for x in r] == list(range(sent)), "every report, numbered without a gap"
    assert [x[4] for x in r] == [struct.pack("<BhhB", 0, i, -i, 0) for i in range(sent)]
    assert adds == [(i, i, -i, 0, 0, 0) for i in range(sent)], "an ADD for each"
    assert c.ask(T_COUNTERS)[0][5] == 0, "none dropped"
    wire = sum(5 + len(p) for t, p in fr if t in (T_ADD, T_REPORT)) / sent
    record(reports_per_s=8000, baud=4_000_000, sent=sent, arrived=len(r), dropped=0,
           bytes_per_report=round(wire, 1))


def test_build_without_medius_keeps_text_and_frames(record):
    """The decoder can be built without the Medius binary format to save room.  MAKCU
    text and the app0 lane work as before; a Medius frame does nothing and is not
    answered."""
    c = Ctrl("tb_ctrl_text")
    c.drain()
    # a Medius MOVE whose bytes cannot be taken for the start of a text command
    for seq in range(256):
        mv = medius(0x01, seq, struct.pack("<BhhB", 0, -9, 12, 1))
        if not any(chr(b).isalpha() or b in (0x2E, 0xDE) for b in mv[1:]):
            break
    c.send(b"km.move(1,2)" + mv + frame(T_GET, bytes([T_CONFIG])) + b"km.wheel(3)km.left(1)")
    fr, text = c.drain()
    assert c.ev == [(0, 1, 2), (1, 3, 0)] and (c.a_cmd() >> 36) & 31 == 1
    assert [t for t, _ in fr if t != T_HELLO] == [T_CONFIG]
    assert text == b"km.move(1,2)\r\n>>> km.wheel(3)\r\n>>> km.left(1)\r\n>>> "
    c.run(60000)                        # well past the Medius silence time: nothing is released
    assert (c.a_cmd() >> 36) & 31 == 1
    record(text_commands=3)


# ---------------------------------------------------------------------------------------
# The whole thing: relay core (with host and mouse) and control link, clocked together.
# ---------------------------------------------------------------------------------------

import csv                                                      # noqa: E402
import os                                                       # noqa: E402
import socket                                                   # noqa: E402
import subprocess                                               # noqa: E402
import threading                                                # noqa: E402

import pytest                                                   # noqa: E402

from bench import MS, US                                        # noqa: E402
from usbdev import make_mouse, mouse_report                     # noqa: E402
import test_hs                                                  # noqa: E402
import test_parser                                              # noqa: E402
from test_add_hs import send, poll1, unpack, burst              # noqa: E402


class Both:
    """The core's taps go into the control link, the control link's a_cmd into the core,
    once every 60 MHz clock.  Slow-changing words are carried over every 32 clocks."""

    def __init__(self, b):
        self.c = Ctrl()
        d = b.sim.dut
        self.d = d
        self.tap = d.obj("tap_out").curr
        self.pins = d.obj("pins_out").curr
        self.stat = d.obj("add_out").curr
        self.add_in = d.obj("add_in").next
        self.k = 0
        b.sim.clk60_fns.append(self.tick)

    def tick(self):
        c = self.c
        if self.k & 31 == 0:
            v = self.d.peek("parser_out")
            u = c.u
            u.set("ep_table", (v >> 302) & ((1 << 192) - 1))
            u.set("stats", (v >> 494) & ((1 << 40) - 1))
            u.set("mouse_map", (v >> 534) & ((1 << 54) - 1))
            u.set("hs", (self.pins[1] >> 14) & 1)
            u.set("a_stat", self.stat[0])
        self.k += 1
        t = self.tap
        c.clock(t[0] | (t[1] << 32) | (t[2] << 64))
        a = c._acmd.curr
        for i in range(4):
            self.add_in[i] = a[i]

    def talk(self, data=b""):
        """Generator: send these bytes to the FPGA and wait until the line is quiet."""
        c = self.c
        c.send(data)
        last, idle = len(c.out), 0
        while c.rxq or idle < 3:
            yield 20 * US
            if len(c.out) != last or c._t is not None:
                last, idle = len(c.out), 0
            else:
                idle += 1

    def take(self):
        """Frames and other bytes that came since the last take."""
        c = self.c
        data, c.out = bytes(c.out), bytearray()
        return split(data)


def get(both, what):
    """Generator: GET; the payloads of that type that came back."""
    yield from both.talk()
    both.take()
    yield from both.talk(frame(T_GET, bytes([what])))
    return [p for t, p in both.take()[0] if t == what]


def find_app0():
    """The built app0, or None (no Rust toolchain: that part of the test is left out)."""
    import test_apps
    if test_apps.CARGO is None:
        return None
    r = subprocess.run([test_apps.CARGO, "build", "--release", "--offline"], cwd=test_apps.APPS,
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-3000:]
    return str(test_apps.APPS / "target" / "release" / ("app0.exe" if os.name == "nt" else "app0"))


def replay_to_app0(app0, tmp_path, hello, state, stream):
    """Serve frames that the simulated FPGA produced to the real app0 and let it record.
    hello: the HELLO payload; state: {type: [payloads]} for GET; stream: [(type, payload)]
    sent when app0 turns the stream on.  Returns the rows of its CSV."""
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    port = srv.getsockname()[1]

    def serve():
        s, _ = srv.accept()
        s.sendall(frame(T_HELLO, hello))
        buf = bytearray()
        try:
            while True:
                d = s.recv(4096)
                if not d:
                    break
                buf += d
                while len(buf) >= 5 and len(buf) >= 5 + buf[3]:
                    assert buf[:2] == b"\xA5\x5A"
                    kind, p = buf[2], bytes(buf[4:4 + buf[3]])
                    del buf[:5 + len(p)]
                    if kind == T_GET:
                        s.sendall(b"".join(frame(p[0], x) for x in state.get(p[0], [])))
                    elif kind == T_STREAM and p == b"\x01":
                        s.sendall(b"".join(frame(t, x) for t, x in stream))
        except OSError:
            pass
        s.close()

    th = threading.Thread(target=serve, daemon=True)
    th.start()
    out = tmp_path / "rec.csv"
    r = subprocess.run([app0, "--link", f"tcp:127.0.0.1:{port}", "record", str(out), "--secs", "1"],
                       capture_output=True, text=True, timeout=60)
    srv.close()
    assert r.returncode == 0, (r.stdout[-2000:], r.stderr[-2000:])
    assert " 0 bad frames" in r.stdout and " 0 unmatched ADD frames" in r.stdout, r.stdout
    with open(out, newline="") as f:
        return [{k: int(v) for k, v in row.items()} for row in csv.DictReader(f)]


def test_whole_relay_high_speed_stream_matches_the_host(record, tmp_path):
    """A high-speed mouse behind the relay, commands typed on the serial port, the stream
    on.  Every report the host accepts is in the stream, byte for byte and in order; the
    ADD frames say what was added to which; app0 reads the same from those frames."""
    b = test_hs.hs_bench(seed=61, func=make_mouse(hs_capable=True, mps0=64))
    b.sim.at(3 * MS, b.dev.plug)
    both = Both(b)
    out = {}

    def go():
        yield from test_hs.bring_up(b)
        first = [mouse_report(1, 5, -5), mouse_report(0, 2, 2, 1)]
        assert (yield from send(b, first)) == first
        yield from both.talk()
        fr, _ = both.take()
        assert reports(fr) == [], "nothing is streamed until asked for"

        # at most 30 counts a report; then what the FPGA says about itself
        yield from both.talk(frame(T_SET, struct.pack("<BI", 3, 30)))
        ep = yield from get(both, T_EPTABLE)
        assert len(ep) == 1 and ep[0][0] == 1 and ep[0][2:] == bytes([1, 1, 2, 1]), ep
        slot = ep[0][1]
        lay = yield from get(both, T_LAYOUT)
        assert lay == [bytes([slot]) + struct.pack("<HBHBHBHB", 0, 5, 8, 16, 24, 16, 40, 8) + b"\x00", b""]
        cfg = yield from get(both, T_CONFIG)
        hello = yield from get(both, T_HELLO)
        out["state"] = {T_EPTABLE: ep, T_LAYOUT: lay, T_CONFIG: cfg}
        out["hello"] = hello[-1]

        yield from both.talk(frame(T_STREAM, b"\x01"))
        both.take()
        host, added = [], []            # what the host accepted; what was added to each

        def got(r, add=None, synth=0):
            host.append(r)
            added.append(None if add is None else add + (synth,))

        # burst() drains the relay fully after each step.  Under the one-poll hold the
        # added input rides a report the relay MAKES; the mouse's own report (when it has
        # one) follows unchanged on the next poll.  Every report, made or not, is in the
        # stream with its own ADD frame (synth=1 marks a relay-made report).
        mine = [mouse_report(0, i, -i) for i in range(1, 6)]
        g = yield from burst(b, mine)
        assert g == mine                                    # nothing added yet
        for r in g:
            got(r)

        yield from both.talk(b"km.move(7,9)")               # goes into a made report; the
        b.func.queue(1, mouse_report(0, 1, 1))              # mouse's own report follows
        g = yield from burst(b, [], 1)
        assert [unpack(r) for r in g] == [(0, 7, 9, 0), (0, 1, 1, 0)], [unpack(r) for r in g]
        got(g[0], (7, 9, 0, 0), 1)
        got(g[1])
        yield 5 * US

        yield from both.talk(b"km.move(-4,3)")              # mouse idle: the relay's own report
        g = yield from burst(b, [], 1)
        assert [unpack(r) for r in g] == [(0, -4, 3, 0)], [unpack(r) for r in g]
        got(g[0], (-4, 3, 0, 0), 1)

        yield from both.talk(b"km.left(1)km.move(100,0)")   # a held button, and the limit of 30
        g = yield from burst(b, [], 1)
        assert [unpack(r) for r in g] == [(1, 30, 0, 0), (1, 30, 0, 0), (1, 30, 0, 0), (1, 10, 0, 0)]
        for r, dx in zip(g, (30, 30, 30, 10)):
            got(r, (dx, 0, 0, 1), 1)
        yield from both.talk(b"km.wheel(-2)")
        b.func.queue(1, mouse_report(0b100, 0, 0))          # the mouse's own button with it
        g = yield from burst(b, [], 1)
        assert [unpack(r) for r in g] == [(1, 0, 0, -2), (5, 0, 0, 0)], [unpack(r) for r in g]
        got(g[0], (0, 0, -2, 1), 1)                         # wheel added, left still held
        got(g[1], (0, 0, 0, 1))                             # the mouse's own button, left added
        yield 5 * US
        yield from both.talk(b"km.left(0)")
        g = yield from burst(b, [], 1)
        assert [unpack(r) for r in g] == [(4, 0, 0, 0)], [unpack(r) for r in g]
        got(g[0], (0, 0, 0, 0), 1)

        last = [mouse_report(0, 3, 3), mouse_report(0, -1, 0)]
        for r in (yield from burst(b, last)):
            got(r)
        yield from both.talk()
        out["frames"], out["text"] = both.take()
        out["host"], out["added"] = host, added

    b.run(go(), 800 * MS)
    assert b.host.crc_errors == 0 and b.func.stats["retry"] == 0
    assert b.status()["drop_up"] == 0 and b.status()["drop_down"] == 0

    fr = [f for f in out["frames"] if f[0] in (T_ADD, T_REPORT)]
    rep = reports(fr)
    slot = out["state"][T_EPTABLE][0][1]
    assert [x[4] for x in rep] == out["host"], "the stream is what the host got"
    assert [x[:3] for x in rep] == [(slot, 2, i) for i in range(len(rep))]
    assert [x[3] for x in rep] == sorted(x[3] for x in rep), "time stamps do not go back"
    adds = {}
    for i, (t, p) in enumerate(fr):
        if t == T_ADD:
            a = struct.unpack("<HhhbBB", p)
            assert fr[i + 1][0] == T_REPORT and struct.unpack_from("<H", fr[i + 1][1], 2)[0] == a[0], \
                "an ADD comes just before its REPORT"
            adds[a[0]] = a[1:]
    assert [adds.get(i) for i in range(len(rep))] == out["added"]
    assert out["text"].count(b">>> ") == 6, "and the commands were answered between the frames"

    app0 = find_app0()
    if app0:
        rows = replay_to_app0(app0, tmp_path, out["hello"], out["state"], fr)
        assert len(rows) == len(out["host"])
        for row, r, a in zip(rows, out["host"], out["added"]):
            btn, dx, dy, wh = unpack(r)
            assert (row["buttons"], row["dx"], row["dy"], row["wheel"]) == (btn, dx, dy, wh)
            want = a or (0, 0, 0, 0, 0)
            assert (row["add_dx"], row["add_dy"], row["add_wheel"], row["add_buttons"],
                    row["synth"]) == want
    record(speed="hs", reports=len(rep), with_added_input=len(adds),
           app0="read the same" if app0 else "not run (no Rust toolchain)")


@pytest.mark.parametrize("speed", ["fs", "ls"])
def test_whole_relay_full_and_low_speed_stream(speed, record):
    """At full and low speed nothing is added, and the stream carries the mouse's own
    reports as the parser sees them."""
    func = make_mouse(speed == "ls", mps0=8)
    b = test_parser.bench_for(speed, func, seed=62)
    b.sim.at(3 * MS, b.dev.plug)
    both = Both(b)
    n = 6 if speed == "ls" else 20
    sent = test_parser.mouse_reports(n)
    out = {}

    def go():
        yield from test_parser.bring_up(b, speed)
        ep = yield from get(both, T_EPTABLE)
        assert len(ep) == 1 and ep[0][0] == 1 and ep[0][2:] == bytes([1, 1, 2, 1]), ep
        out["slot"] = ep[0][1]
        yield from both.talk(frame(T_STREAM, b"\x01"))
        both.take()
        for r in sent:
            b.func.queue(1, r)
        assert (yield from b.host.poll(1, 1, n, test_parser.poll_gap(speed))) == sent
        yield from both.talk()
        out["frames"], _ = both.take()

    b.run(go(), 800 * MS)
    rep = reports(out["frames"])
    assert [x[4] for x in rep] == sent
    assert [x[:3] for x in rep] == [(out["slot"], 2, i) for i in range(n)]
    assert not any(t == T_ADD for t, _ in out["frames"])
    record(speed=speed, reports=len(rep))
