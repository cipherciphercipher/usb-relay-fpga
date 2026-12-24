"""Command decoder on its own (rtl/km_cmd.v): bytes in, events and replies out.

MAKCU text commands and Medius binary frames go in as a byte stream; what comes out is
checked on the decoder's event ports (motion, keys, button and axis levels) and on the
reply stream.  Milliseconds are shortened in the wrapper (sim/tb_km.v) so that timed
commands (press, click, string) finish quickly.
"""

import struct

import pytest

from unit_sim import Unit

IN = ("mv_ready", "key_ready", "tx_ready", "phys_btn", "dev_attached", "add_moving", "play_busy",
      "ep_table")
ST = ("rst", "rx_data", "rx_valid")
OUT = ("rx_ready", "tx_data", "tx_valid", "mv_valid", "mv_kind", "mv_now", "mv_x", "mv_y",
       "btn_force_on", "btn_force_off", "btn_lock", "axis_lock", "key_valid", "key_class",
       "key_usage", "key_action", "mv_spread", "mv_us", "mv_empty", "cv_we", "cv_addr", "cv_data", "play_go",
       "play_addr", "play_cnt", "play_stop", "sel_m", "sel_k")

PRESS, RELEASE, BLOCK, UNBLOCK, RELEASE_ALL, UNBLOCK_ALL = 1, 0, 3, 4, 5, 6
PROMPT = b"\r\n>>> "


def s16(v):
    return v - 65536 if v & 0x8000 else v


class Km:
    def __init__(self):
        self.u = u = Unit("tb_km", ["rtl/km_cmd.v", "sim/tb_km.v"], IN, ST, OUT)
        for n, v in (("mv_ready", 1), ("key_ready", 1), ("tx_ready", 1), ("phys_btn", 0),
                     ("dev_attached", 1), ("add_moving", 0), ("play_busy", 0),
                     ("ep_table", 0)):
            u.set(n, v)
        u.clock(rst=1)
        u.clock(rst=1)

    def run(self, data, idle=3000, limit=None):
        """Send bytes, then wait.  Returns (reply bytes, events).  With tx_ready low the
        reply bytes mean nothing (the byte on offer is seen again every clock)."""
        u = self.u
        if isinstance(data, str):
            data = data.encode()
        q = list(data)
        tx, ev, n, steps = bytearray(), [], 0, 0
        while q or n < idle:
            steps += 1
            assert limit is None or steps < limit, "the bytes sent were never all taken"
            kw = {}
            if q and u.get("rx_ready"):
                kw = dict(rx_data=q.pop(0), rx_valid=1)
            elif not q:
                n += 1
            if u.get("tx_valid"):
                tx.append(u.get("tx_data"))
            if u.get("mv_valid"):
                ev.append(("mv", u.get("mv_kind"), u.get("mv_now"), s16(u.get("mv_x")),
                           s16(u.get("mv_y"))))
            if u.get("key_valid"):
                ev.append(("key", u.get("key_usage"), u.get("key_action")))
            if u.get("mv_valid") and u.get("mv_spread"):
                if u.get("mv_us"):
                    ev.append(("spread_us", u.get("mv_spread"), u.get("mv_empty")))
                else:
                    ev.append(("spread", u.get("mv_spread")))
            if u.get("cv_we"):
                d = u.get("cv_data")
                ev.append(("step", u.get("cv_addr"), d >> 24, (d >> 12) & 0xFFF, d & 0xFFF))
            if u.get("play_go"):
                ev.append(("play", u.get("play_addr"), u.get("play_cnt")))
            if u.get("play_stop"):
                ev.append(("stop",))
            u.clock(**kw)
        return bytes(tx), ev

    def levels(self):
        u = self.u
        return (u.get("btn_force_on"), u.get("btn_force_off"), u.get("btn_lock"),
                u.get("axis_lock"))

    def cmd(self, text, reply=b""):
        """One text command: checks the echo, the reply and the prompt; returns the events."""
        tx, ev = self.run(text)
        want = text.encode() + b"\r\n" + (reply + b"\r\n" if reply else b"") + b">>> "
        assert tx == want, (text, tx)
        return ev


@pytest.fixture(scope="module")
def km():
    return Km()


def test_motion_commands(km):
    assert km.cmd("km.move(10,-5)") == [("mv", 0, 0, 10, -5)]
    assert km.cmd("km.move_now(3,4)") == [("mv", 0, 1, 3, 4)]
    assert km.cmd("km.wheel(-2)") == [("mv", 1, 0, -2, 0)]
    assert km.cmd("km.pan(2)") == [("mv", 2, 0, 2, 0)]
    assert km.cmd("km.move(100000,-100000)") == [("mv", 0, 0, 32767, -32768)]    # clamped
    # the short forms MAKCU accepts, two commands in one write
    tx, ev = km.run("move(1,2)\r\n.move(3,4,)")
    assert ev == [("mv", 0, 0, 1, 2), ("mv", 0, 0, 3, 4)]
    assert km.cmd("km.silent(5,5)") == [("mv", 0, 0, 5, 5), ("mv", 0, 0, -5, -5)]


def test_buttons_and_locks(km):
    k = Km()
    assert k.cmd("km.left(1)") == [] and k.levels() == (0b00001, 0, 0, 0)
    assert k.cmd("km.left()", b"2") == []                    # 2 = held by a command
    assert k.cmd("km.right(1)") == [] and k.levels() == (0b00011, 0, 0, 0)
    k.cmd("km.left(0)")
    k.cmd("km.right(0)")
    assert k.levels() == (0, 0, 0, 0)
    k.cmd("km.lock_ml(1)")
    k.cmd("km.lock_mx(1)")
    assert k.levels() == (0, 0, 0b00001, 0b000011)
    assert k.cmd("km.lock_mx()", b"1") == []
    k.cmd("km.lock_mx(0)")
    k.cmd("km.lock_ml(0)")
    assert k.levels() == (0, 0, 0, 0)
    # click: down, a short hold, up again
    k.cmd("km.click(1)")
    assert k.levels() == (0, 0, 0, 0)
    # the real mouse's buttons are reported back
    k.u.set("phys_btn", 0b00100)
    assert k.cmd("km.middle()", b"1") == []                  # 1 = held on the real mouse
    assert k.cmd("km.left()", b"0") == []
    k.u.set("phys_btn", 0)


def test_replies_nobody_reads_do_not_hold_commands_back():
    """The PC has stopped reading replies.  A MAKCU's serial line never holds a command
    back for that: what nobody reads is lost.  Every command still runs, at once; the
    replies that found no room are not sent; and when the PC reads again it gets whole
    replies only, then the latest button state, and new replies as usual."""
    import re
    k = Km()
    k.cmd("km.buttons(1)")
    k.u.set("tx_ready", 0)
    n = 300
    text = "".join(f"km.move({i},1)" for i in range(1, n + 1))
    _, ev = k.run(text, limit=40 * len(text) + 5000)
    assert [e[3] for e in ev if e[0] == "mv"] == list(range(1, n + 1))    # every move, in order
    k.run("km.left(1)", limit=5000)
    assert k.levels()[0] == 0b00001                       # a press is not held back either
    k.u.set("phys_btn", 0b00010)                          # real buttons change meanwhile
    k.run("", idle=50)
    k.u.set("phys_btn", 0b00110)
    k.run("", idle=50)

    k.u.set("tx_ready", 1)                                # the PC reads again
    tx, _ = k.run("", idle=30000)
    m = re.fullmatch(rb"((?:km\.move\(\d+,1\)\r\n>>> )+)(.*)", tx, re.S)
    assert m, tx[-80:]
    first = re.findall(rb"km\.move\((\d+),1\)", m.group(1))
    assert [int(x) for x in first] == list(range(1, len(first) + 1))     # the oldest, each whole
    assert len(first) < n                                 # the rest were thrown away
    assert m.group(2) == b"km.\x06\r\n", m.group(2)        # then the latest button state, once
    assert k.cmd("km.left()", b"2") == []                 # and replies come again (2: held by the tool)
    k.cmd("km.left(0)")


def test_keyboard_commands(km):
    assert km.cmd("km.down(4)") == [("key", 0x04, PRESS)]
    assert km.cmd("km.up(4)") == [("key", 0x04, RELEASE)]
    assert km.cmd("km.down('a')") == [("key", 0x04, PRESS)]
    assert km.cmd("km.up('a')") == [("key", 0x04, RELEASE)]
    assert km.cmd("km.down(shift)") == [("key", 0xE1, PRESS)]
    assert km.cmd("km.up(shift)") == [("key", 0xE1, RELEASE)]
    assert km.cmd("km.press(4)") == [("key", 0x04, PRESS), ("key", 0x04, RELEASE)]
    assert km.cmd("km.multidown(4,5,6)") == [("key", u, PRESS) for u in (4, 5, 6)]
    assert km.cmd("km.multiup(4,5,6)") == [("key", u, RELEASE) for u in (4, 5, 6)]
    assert km.cmd("km.mask(4,1)") == [("key", 0x04, BLOCK)]
    assert km.cmd("km.mask(4,0)") == [("key", 0x04, UNBLOCK)]
    assert km.cmd("km.init()") == [("key", 0, RELEASE_ALL)]


def test_pressed_keys_are_remembered():
    """km.isdown answers from the list of keys the commands hold down; km.init and the
    automatic release empty it."""
    k = Km()
    assert k.cmd("km.isdown(4)", b"0") == []
    k.cmd("km.down(4)")
    k.cmd("km.down('z')")                 # usage 0x1D: another word of the list
    k.cmd("km.down(231)")                 # the last usage of all but 24
    assert k.cmd("km.isdown(4)", b"1") == [] and k.cmd("km.isdown('z')", b"1") == []
    assert k.cmd("km.isdown(231)", b"1") == [] and k.cmd("km.isdown(5)", b"0") == []
    k.cmd("km.up(4)")
    assert k.cmd("km.isdown(4)", b"0") == [] and k.cmd("km.isdown('z')", b"1") == []
    k.cmd("km.press(6)")                  # down and up again: not held afterwards
    assert k.cmd("km.isdown(6)", b"0") == []
    assert k.cmd("km.init()") == [("key", 0, RELEASE_ALL)]
    for key in ("4", "'z'", "231"):
        assert k.cmd("km.isdown(%s)" % key, b"0") == []
    # a key pressed after that is found again
    k.cmd("km.down('z')")
    assert k.cmd("km.isdown('z')", b"1") == [] and k.cmd("km.isdown(231)", b"0") == []
    # automatic release: 50 ms without a command and everything held is let go
    tx, ev = k.run("km.autorelease(50)", idle=3000)
    assert ev == [("key", 0, RELEASE_ALL)]
    assert k.cmd("km.isdown('z')", b"0") == []
    tx, ev = k.run("km.isdown(4)", idle=3000)
    assert ev == []                       # nothing held: nothing to release
    k.cmd("km.autorelease(0)")


def test_string_types_each_character(km):
    """'aB' is a, then shift + b.  Free text is not a key name and must not be refused."""
    ev = km.cmd('km.string("aB")')
    assert ev == [("key", 0x04, PRESS), ("key", 0x04, RELEASE),
                  ("key", 0xE1, PRESS), ("key", 0x05, PRESS),
                  ("key", 0x05, RELEASE), ("key", 0xE1, RELEASE)]
    assert len(km.cmd("km.string('hello')")) == 10


def test_errors_are_reported_and_harmless(km):
    for bad in ("km.bogus(1)", "km.down(zz)", "km.move(1)", "km.wheel()"):
        tx, ev = km.run(bad)
        assert tx == bad.encode() + b"\r\nERR" + PROMPT and ev == [], bad
    assert km.cmd("km.move(1,1)") == [("mv", 0, 0, 1, 1)]    # still alive


def test_slow_consumer_loses_nothing(km):
    """The engine is not ready for a while: events wait, later commands wait behind them."""
    k = Km()
    k.u.set("mv_ready", 0)
    k.u.set("key_ready", 0)
    q = list(b"km.move(1,2)km.down(4)km.move(3,4)")
    seen = []
    for i in range(6000):
        if i == 2500:
            assert seen == []
            k.u.set("mv_ready", 1)
            k.u.set("key_ready", 1)
        kw = {}
        if q and k.u.get("rx_ready"):
            kw = dict(rx_data=q.pop(0), rx_valid=1)
        if k.u.get("mv_valid") and k.u.get("mv_ready"):
            seen.append((s16(k.u.get("mv_x")), s16(k.u.get("mv_y"))))
        if k.u.get("key_valid") and k.u.get("key_ready"):
            seen.append(k.u.get("key_usage"))
        k.u.clock(**kw)
    assert seen == [(1, 2), 4, (3, 4)]


def crc_ccitt(data):
    c = 0xFFFF
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


def frame(typ, seq, payload):
    body = bytes([typ, seq]) + struct.pack("<H", len(payload)) + bytes(payload)
    return b"\xA5" + body + struct.pack("<H", crc_ccitt(body))


def test_medius_frames():
    k = Km()
    move = frame(0x01, 1, struct.pack("<BhhB", 0, 300, -200, 0))
    tx, ev = k.run(move)
    assert ev == [("mv", 0, 0, 300, -200)]
    assert tx[:1] == b"\xA5"                                 # the one-time hello reply
    tx, ev = k.run(frame(0x01, 2, struct.pack("<BhB", 1, -3, 0)))
    assert ev == [("mv", 1, 0, -3, 0)] and tx == b""
    # a damaged frame is dropped and the stream recovers
    bad = bytearray(move)
    bad[6] ^= 0x10
    tx, ev = k.run(bytes(bad))
    assert ev == [] and tx == b""
    tx, ev = k.run(frame(0x01, 3, struct.pack("<BhhB", 0, 7, 8, 1)))
    assert ev == [("mv", 0, 1, 7, 8)]
    # add input: left button down, key 0x1A down, then reset releases everything
    k.run(frame(0x03, 4, struct.pack("<BHB", 0, 0, 1)))
    assert k.levels()[0] == 0b00001
    tx, ev = k.run(frame(0x03, 5, struct.pack("<BHB", 1, 0x1A, 1)))
    assert ev == [("key", 0x1A, PRESS)]
    tx, ev = k.run(frame(0x04, 6, b"\x00"))
    assert k.levels() == (0, 0, 0, 0)
    assert ev == [("key", 0, RELEASE_ALL), ("key", 0, UNBLOCK_ALL), ("mv", 3, 0, 0, 0)]
    # text commands still work on the same stream
    assert k.cmd("km.move(1,1)") == [("mv", 0, 0, 1, 1)]


def test_curve_commands(km):
    # a move with a third argument is spread over that many milliseconds
    assert km.cmd("km.move(100,-50,20)") == [("mv", 0, 0, 100, -50), ("spread", 20)]
    assert km.cmd("km.move(100,-50)") == [("mv", 0, 0, 100, -50)]
    assert km.cmd("km.move_now(1,1,20)") == [("mv", 0, 1, 1, 1)]
    # steps of a stored curve: index, microseconds, dx, dy
    assert km.cmd("km.curve(5,1000,-3,7)") == [("step", 5, 1000, 0xFFD, 7)]
    assert km.cmd("km.curve(2047,4095,2047,-2048)") == [("step", 2047, 4095, 2047, 0x800)]
    assert km.cmd("km.play(5,40)") == [("play", 5, 40)]
    assert km.cmd("km.play()", b"0") == []
    km.u.set("play_busy", 1)
    assert km.cmd("km.play()", b"1") == []
    km.u.set("play_busy", 0)
    assert km.cmd("km.stop()") == [("stop",)]
    for bad in ("km.curve(2048,10,0,0)", "km.curve(0,0,1,1)", "km.curve(0,4096,1,1)",
                "km.curve(0,10,2048,0)", "km.curve(0,10,0,-2049)", "km.curve(1,2,3)",
                "km.play(2047,2)", "km.play(0,0)", "km.play(5)"):
        tx, ev = km.run(bad)
        assert tx.endswith(b"ERR" + PROMPT) and ev == [], bad


def ep_entry(kind, addr, ep, iface=0, configured=1):
    return (1 << 23) | (configured << 22) | (kind << 20) | (addr << 13) | (ep << 9) | iface


def test_choosing_device_and_endpoint():
    """Several devices behind a hub: list the parser's table, choose which mouse and
    which keyboard get the added input."""
    k = Km()
    table = [ep_entry(2, 3, 1), ep_entry(1, 4, 1), ep_entry(2, 5, 2), ep_entry(3, 5, 3),
             ep_entry(2, 6, 1, configured=0)]
    k.u.set("ep_table", sum(e << (24 * i) for i, e in enumerate(table)))
    assert k.cmd("km.ep(0)", b"200301") == []
    assert k.cmd("km.ep(1)", b"100401") == []
    assert k.cmd("km.ep(2)", b"200502") == []
    assert k.cmd("km.ep(3)", b"300503") == []
    assert k.cmd("km.ep(4)", b"0") == []                     # not configured
    assert k.cmd("km.ep(7)", b"0") == []                     # empty
    assert k.cmd("km.use_mouse()", b"8") == []               # 8 = first found
    k.cmd("km.use_mouse(2)")
    k.cmd("km.use_kbd(1)")
    assert (k.u.get("sel_m"), k.u.get("sel_k")) == (0b1010, 0b1001)
    assert k.cmd("km.use_mouse()", b"2") == []
    for bad in ("km.use_mouse(1)", "km.use_kbd(0)", "km.use_mouse(4)", "km.use_mouse(7)",
                "km.use_mouse(9)", "km.ep(8)", "km.ep()"):
        tx, ev = k.run(bad)
        assert tx.endswith(b"ERR" + PROMPT), bad
    assert (k.u.get("sel_m"), k.u.get("sel_k")) == (0b1010, 0b1001)
    k.cmd("km.use_mouse(-1)")
    assert k.u.get("sel_m") == 0


def test_play_while_busy_is_refused():
    """km.play() sent while something is still playing is answered ERR, not accepted and
    then dropped."""
    k = Km()
    k.u.set("play_busy", 1)
    tx, ev = k.run("km.play(5,40)")
    assert tx.endswith(b"ERR" + PROMPT) and ev == []
    k.u.set("play_busy", 0)
    assert k.cmd("km.play(5,40)") == [("play", 5, 40)]     # still works when idle


def test_de_ad_frame_after_medius_frame_reads_its_own_length():
    """A DE AD frame on the first byte after a Medius frame must read its own length, not
    a stale one, and must not swallow the commands behind it."""
    k = Km()
    tx, ev = k.run(frame(0x01, 1, struct.pack("<BhhB", 0, 300, -200, 0))
                   + b"\xDE\xAD\x02\x00\x11\x22" + b"km.move(1,1)")
    assert ev == [("mv", 0, 0, 300, -200), ("mv", 0, 0, 1, 1)]
    # the parser is not still inside a long payload
    assert k.cmd("km.move(2,2)") == [("mv", 0, 0, 2, 2)]


def test_huge_numbers_are_refused_not_wrapped():
    """A number that does not fit in 32 bits is refused, not wrapped into range."""
    k = Km()
    tx, ev = k.run("km.move(2147483648,-2147483649)")
    assert tx.endswith(b"ERR" + PROMPT) and ev == []
    tx, ev = k.run("km.click(4294967297)")
    assert tx.endswith(b"ERR" + PROMPT) and ev == []
    # values that still fit are unaffected
    assert k.cmd("km.move(100000,-100000)") == [("mv", 0, 0, 32767, -32768)]


def test_unclosed_quote_recovers_at_line_end():
    """An unclosed quote must not swallow every later command without bound: once the
    line has overflowed it is dropped at the next line end and parsing resumes."""
    k = Km()
    tx, ev = k.run("km.down('a)\r\n" + "km.move(1,1)\r\n" * 60 + "km.move(7,7)\r\n",
                   idle=6000)
    assert ev and ev[-1] == ("mv", 0, 0, 7, 7)
    assert ev.count(("mv", 0, 0, 1, 1)) >= 20
    # a line break inside a short (non-overflowing) string is still typed, not a line end
    tx, ev = k.run('km.string("a\nb")')
    assert ev == [("key", 0x04, PRESS), ("key", 0x04, RELEASE),
                  ("key", 0x28, PRESS), ("key", 0x28, RELEASE),
                  ("key", 0x05, PRESS), ("key", 0x05, RELEASE)]


def test_key_number_above_255_is_refused():
    """A numeric key outside 0..255 is refused rather than cut to 8 bits and acting on a
    different key."""
    k = Km()
    for bad in ("km.down(260)", "km.up(260)", "km.press(260)", "km.isdown(260)",
                "km.multidown(4,260)", "km.multiup(260)", "km.mask(260,1)", "km.down(-1)"):
        tx, ev = k.run(bad)
        assert tx.endswith(b"ERR" + PROMPT) and ev == [], bad
    # keys that do fit still act
    assert k.cmd("km.down(255)") == [("key", 0xFF, PRESS)]
    assert k.cmd("km.down(4)") == [("key", 0x04, PRESS)]
    assert k.cmd("km.multidown(4,5,6)") == [("key", u, PRESS) for u in (4, 5, 6)]


def test_timed_steps_and_empty_reports(km):
    # km.step(dt_us, dx, dy): a move spread over microseconds; (0, 0) ends in a report with
    # no movement; one argument only waits
    assert km.cmd("km.step(375,3,-2)") == [("mv", 0, 0, 3, -2), ("spread_us", 375, 0)]
    assert km.cmd("km.step(65535,1,0)") == [("mv", 0, 0, 1, 0), ("spread_us", 65535, 0)]
    assert km.cmd("km.step(250,0,0)") == [("mv", 0, 0, 0, 0), ("spread_us", 250, 1)]
    assert km.cmd("km.step(250)") == [("mv", 0, 0, 0, 0), ("spread_us", 250, 0)]
    # a plain move of nothing is passed on (the relay makes a report with no movement of it)
    assert km.cmd("km.move(0,0)") == [("mv", 0, 0, 0, 0)]
    # a move after a step is in milliseconds again
    assert km.cmd("km.move(5,5,2)") == [("mv", 0, 0, 5, 5), ("spread", 2)]
    # a stored step that ends in a report with no movement: dx = -2048, which no move may use
    assert km.cmd("km.curve(7,375,0,0,1)") == [("step", 7, 375, 0x800, 0)]
    for bad in ("km.step(0,1,1)", "km.step(65536,1,1)", "km.step(100,1)", "km.step()",
                "km.step(100,1,1,1)", "km.curve(0,10,-2048,0)", "km.curve(0,10,1,0,1)",
                "km.curve(0,10,0,0,2)", "km.curve(0,10,0,0,0)"):
        reply, ev = km.run(bad + "\r\n")
        assert ev == [] and b"ERR" in reply, bad
