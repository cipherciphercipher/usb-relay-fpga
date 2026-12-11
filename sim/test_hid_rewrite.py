"""hid_hs_rewrite on its own: keyboard reports with keys added and blocked, and mouse
reports with movement, wheel and buttons added.

Keyboard: the three places a key can sit in a report: the modifier byte, the key array
(one usage per byte) and the key bitmap of an NKRO keyboard (one bit per usage).

Mouse: 8-bit fields (saturating), 16-bit fields, and 12-bit X and Y packed into three
bytes, each against a small model in Python.  Mouse fields are also tested through the
whole relay in test_add_hs.py.

The module changes bytes in the clock they pass and puts the CRC16 of the changed payload
where the device's CRC was, so what comes out has to be a valid packet again.
"""

import random

import pytest

import usbcodec as uc
from unit_sim import Unit

MAP = ("m_id", "m_btn_off", "m_btn_n", "m_x_off", "m_x_w", "m_y_off", "m_y_w", "m_wh_off",
       "m_wh_w", "m_pan_ok", "m_pan_off", "k_id", "k_mod_ok", "k_mod_off", "k_keys_off",
       "k_n_keys", "k_bm_off", "k_bm_first", "k_bm_n")
APPLY = ("take_x", "take_y", "take_wh", "take_pan", "btn_set", "btn_clr", "axis_block", "key_add",
         "key_blk")
STROBES = ("rst", "s_sop", "s_valid", "s_data", "go", "go_kind", "go_len")
OUTPUTS = ("o_data", "live")

BOOT = dict(k_mod_ok=1, k_mod_off=0, k_keys_off=2, k_n_keys=6, k_bm_n=0)
NKRO = dict(k_mod_ok=1, k_mod_off=0, k_n_keys=0, k_bm_off=1, k_bm_first=0x04, k_bm_n=0x70)
HYBRID = dict(k_mod_ok=1, k_mod_off=1, k_keys_off=2, k_n_keys=6, k_bm_off=8, k_bm_first=0x00,
              k_bm_n=0xA0)
NO_MOD = dict(k_mod_ok=0, k_n_keys=0, k_bm_off=0, k_bm_first=0x00, k_bm_n=0xE8)   # mods in the bitmap
LAYOUTS = {"boot": (BOOT, 8), "nkro": (NKRO, 15), "hybrid": (HYBRID, 28), "no_mod": (NO_MOD, 29)}


def pack(usages, n):
    usages = list(usages) + [0] * (n - len(usages))
    return sum(u << (8 * i) for i, u in enumerate(usages))


class Rewrite:
    def __init__(self):
        self.u = Unit("hid_hs_rewrite", ["rtl/hid_add_input.v"], MAP + APPLY, STROBES, OUTPUTS)
        for n in MAP + APPLY:
            self.u.set(n, 0)
        self.u.clock(rst=1)
        self.out = []

    def byte(self, **kw):
        self.u.settle(**kw)                             # o_data is combinational
        self.out.append(self.u.get("o_data"))
        self.u.clock(**kw)

    def packet(self, pid, payload, is_rpt=1, kind=1, length=None, gap=True):
        """One DATA packet through the module.  Returns the payload that came out, after
        checking that the packet is whole: PID untouched, CRC right.  gap=False sends the
        bytes in consecutive clocks, as they arrive at high speed."""
        self.out = []
        raw = uc.data(pid, bytes(payload))
        self.byte(s_sop=1, s_data=raw[0], go=is_rpt, go_kind=kind,
                  go_len=len(payload) if length is None else length)
        for b in raw[1:]:
            self.byte(s_valid=1, s_data=b)
            if gap:
                self.u.clock()                          # a clock with no byte in between
        out = bytes(self.out)
        assert out[0] == raw[0]
        if length is None:
            assert out == uc.data(pid, out[1:-2]), "the CRC of the changed packet is wrong"
        return out[1:-2]


def model(layout, payload, add, blk):
    """What the report should look like afterwards."""
    L = dict(k_mod_ok=0, k_mod_off=0, k_keys_off=0, k_n_keys=0, k_bm_off=0, k_bm_first=0, k_bm_n=0)
    L.update(layout)
    out = bytearray(payload)

    def is_mod(u):
        return L["k_mod_ok"] and 0xE0 <= u <= 0xE7

    def in_map(u):
        return L["k_bm_n"] and L["k_bm_first"] <= u < L["k_bm_first"] + L["k_bm_n"]

    def bit(u, value):
        d = u - L["k_bm_first"]
        i = L["k_bm_off"] + d // 8
        if i < len(out):
            out[i] = (out[i] | (1 << (d % 8))) if value else (out[i] & ~(1 << (d % 8)))

    def mod(u, value):
        i = L["k_mod_off"]
        if i < len(out):
            out[i] = (out[i] | (1 << (u & 7))) if value else (out[i] & ~(1 << (u & 7)))

    arr = range(L["k_keys_off"], min(len(out), L["k_keys_off"] + L["k_n_keys"]))
    for value, usages in ((0, blk), (1, add)):          # blocked first, then added
        for u in usages:
            if not u:
                continue
            if is_mod(u):
                mod(u, value)
            if in_map(u):
                bit(u, value)
        if value == 0:
            for i in arr:
                if out[i] and out[i] in usages:
                    out[i] = 0
    todo = [u for u in add if u and not is_mod(u) and not in_map(u)]
    for i in arr:
        if out[i] == 0 and todo:
            out[i] = todo.pop(0)
    return bytes(out)


def run(layout, payload, add=(), blk=(), **kw):
    r = Rewrite()
    for k, v in layout.items():
        r.u.set(k, v)
    r.u.set("key_add", pack(add, 6))
    r.u.set("key_blk", pack(blk, 4))
    return r.packet(uc.DATA0, payload, **kw)


def test_boot_array_add_block_and_modifiers():
    held = bytes([0x02, 0, 0x04, 0x05, 0, 0, 0, 0])            # left shift, A, B
    got = run(BOOT, held, add=[0x1A, 0xE0, 0x16], blk=[0x05, 0xE1])
    #        ctrl on, shift off   A     W     S (B was blocked, its slot is free)
    assert got == bytes([0x01, 0, 0x04, 0x1A, 0x16, 0, 0, 0])


def test_nkro_bitmap_add_and_block():
    rpt = bytearray(15)
    rpt[1] |= 1 << 0                                            # A (usage 4) held
    rpt[1 + (0x1A - 4) // 8] |= 1 << ((0x1A - 4) % 8)           # W held
    got = run(NKRO, rpt, add=[0x07, 0x2C, 0xE2], blk=[0x1A])
    want = bytearray(rpt)
    want[0] |= 1 << 2                                           # left alt
    want[1] |= 1 << 3                                           # D = usage 7
    want[1 + (0x2C - 4) // 8] |= 1 << ((0x2C - 4) % 8)          # space
    want[1 + (0x1A - 4) // 8] &= ~(1 << ((0x1A - 4) % 8))       # W blocked
    assert got == bytes(want)


def test_key_outside_the_bitmap_is_left_alone():
    got = run(NKRO, bytes(15), add=[0x80, 0x03], blk=[0x90])    # none has a bit, no array
    assert got == bytes(15)


def test_other_packets_pass_untouched():
    data = bytes(range(1, 16))
    # not marked as a report: every byte as it came, CRC included
    r = Rewrite()
    for k, v in NKRO.items():
        r.u.set(k, v)
    r.u.set("key_add", pack([0x07], 6))
    assert r.packet(uc.DATA1, data, is_rpt=0) == data
    assert bytes(r.out) == uc.data(uc.DATA1, data)
    # a handshake where a report was expected (the device answered NAK)
    r.out = []
    r.byte(s_sop=1, s_data=uc.pid_byte(uc.NAK), go=1, go_kind=1, go_len=15)
    assert r.out == [uc.pid_byte(uc.NAK)] and r.u.get("live") == 0


def test_report_with_another_id_is_left_alone():
    r = Rewrite()
    for k, v in dict(k_id=6, k_mod_ok=1, k_mod_off=1, k_keys_off=3, k_n_keys=6).items():
        r.u.set(k, v)
    r.u.set("key_add", pack([0x04, 0xE0], 6))
    mine = bytes([6, 0, 0, 0, 0, 0, 0, 0, 0])
    other = bytes([2, 0, 0, 0, 0, 0, 0, 0, 0])
    assert r.packet(uc.DATA0, mine) == bytes([6, 0x01, 0, 0x04, 0, 0, 0, 0, 0])
    assert r.u.get("live") == 1
    assert r.packet(uc.DATA1, other) == other
    assert bytes(r.out) == uc.data(uc.DATA1, other) and r.u.get("live") == 0


def test_wrong_length_breaks_the_crc():
    """A report longer than expected must not reach the host looking valid: the CRC bytes
    were put where the shorter report would have ended."""
    r = Rewrite()
    for k, v in BOOT.items():
        r.u.set(k, v)
    r.u.set("key_add", pack([0x04], 6))
    for actual in (9, 10, 12, 20, 7, 5):
        r.packet(uc.DATA0, bytes(actual), length=8)
        out = bytes(r.out)
        assert out != uc.data(uc.DATA0, out[1:-2]), actual
    # with nothing to change, a report of any length leaves exactly as it came
    r.u.set("key_add", 0)
    for actual in (5, 8, 10, 20):
        r.packet(uc.DATA0, bytes(range(actual)), length=8)
        assert bytes(r.out) == uc.data(uc.DATA0, bytes(range(actual))), actual


@pytest.mark.parametrize("name", list(LAYOUTS))
def test_random_against_model(name):
    layout, length = LAYOUTS[name]
    rng = random.Random(name)
    pool = [0x04, 0x05, 0x06, 0x07, 0x1A, 0x16, 0x2C, 0x28, 0x39, 0x65, 0x73, 0x74, 0x9F, 0xA0,
            0xE0, 0xE1, 0xE2, 0xE5, 0xE7]
    r = Rewrite()
    for k, v in layout.items():
        r.u.set(k, v)
    for _ in range(300):
        payload = bytearray(length)
        for i in range(length):
            if rng.random() < 0.3:
                payload[i] = rng.choice(pool) if rng.random() < 0.6 else rng.randrange(256)
        add = rng.sample(pool, rng.randrange(0, 7))
        add += [0] * (6 - len(add))
        rng.shuffle(add)
        blk = rng.sample([u for u in pool if u not in add], rng.randrange(0, 5))
        blk += [0] * (4 - len(blk))
        rng.shuffle(blk)
        r.u.set("key_add", pack(add, 6))
        r.u.set("key_blk", pack(blk, 4))
        got = r.packet(uc.DATA1, payload)
        want = model(layout, payload, add, blk)
        assert got == want, (name, bytes(payload).hex(), add, blk, got.hex(), want.hex())


# ------------------------------------------------------------------------------- mouse
M_BOOT = dict(m_btn_off=0, m_btn_n=5, m_x_off=1, m_x_w=8, m_y_off=2, m_y_w=8, m_wh_off=3, m_wh_w=8)
M_16 = dict(m_btn_off=0, m_btn_n=5, m_x_off=1, m_x_w=16, m_y_off=3, m_y_w=16, m_wh_off=5, m_wh_w=8)
M_16_ID = dict(m_id=2, m_btn_off=1, m_btn_n=16, m_x_off=3, m_x_w=16, m_y_off=5, m_y_w=16,
               m_wh_off=7, m_wh_w=16)
# X is byte 1 and the low half of byte 2, Y the high half of byte 2 and byte 3
M_P12 = dict(m_btn_off=0, m_btn_n=8, m_x_off=1, m_x_w=12, m_y_off=2, m_y_w=12, m_wh_off=4, m_wh_w=8)
M_P12_ID = dict(m_id=1, m_btn_off=1, m_btn_n=5, m_x_off=2, m_x_w=12, m_y_off=3, m_y_w=12,
                m_wh_off=5, m_wh_w=8)
# with a horizontal scroll byte behind the wheel
M_16_PAN = dict(M_16, m_pan_ok=1, m_pan_off=6)
M_BOOT_PAN_ID = dict(m_id=4, m_btn_off=1, m_btn_n=5, m_x_off=2, m_x_w=8, m_y_off=3, m_y_w=8,
                     m_wh_off=4, m_wh_w=8, m_pan_ok=1, m_pan_off=5)
M_P12_PAN = dict(M_P12, m_pan_ok=1, m_pan_off=5)
# the scroll byte in front of the wheel, so that a payload byte follows it
M_BOOT_PAN_MID = dict(m_btn_off=0, m_btn_n=5, m_x_off=1, m_x_w=8, m_y_off=2, m_y_w=8,
                      m_pan_ok=1, m_pan_off=3, m_wh_off=4, m_wh_w=8)
M_16_PAN_MID = dict(m_btn_off=0, m_btn_n=5, m_x_off=1, m_x_w=16, m_y_off=3, m_y_w=16,
                    m_pan_ok=1, m_pan_off=5, m_wh_off=6, m_wh_w=8)
M_LAYOUTS = {"boot8": (M_BOOT, 4), "x16": (M_16, 6), "x16_id": (M_16_ID, 9),
             "packed12": (M_P12, 5), "packed12_id": (M_P12_ID, 6),
             "x16_pan": (M_16_PAN, 7), "boot8_pan_id": (M_BOOT_PAN_ID, 6),
             "packed12_pan": (M_P12_PAN, 6), "boot8_pan_mid": (M_BOOT_PAN_MID, 5),
             "x16_pan_mid": (M_16_PAN_MID, 7)}
TAKE_MAX = {0: 0, 8: 127, 12: 1023, 16: 16383}      # what hid_add_state hands out at most


def s8(v):
    return v - 256 if v & 0x80 else v


def mouse_model(L, payload, tx, ty, tw, bset, bclr, blk, tp=0):
    """What a mouse report should look like afterwards.  blk: mx+ mx- my+ my- mw+ mw-."""
    out = bytearray(payload)
    if L.get("m_id") and payload[0] != L["m_id"]:
        return bytes(out)
    n = L["m_btn_n"]
    if n:
        mask = 0xFF if n >= 8 else (1 << n) - 1
        i = L["m_btn_off"]
        out[i] = (out[i] & ~(bclr & mask)) | (bset & mask)
    p12 = L["m_x_w"] == 12 and L["m_y_w"] == 12
    for off, w, take, pos, neg in ((L["m_x_off"], L["m_x_w"], tx, blk & 1, blk & 2),
                                   (L["m_y_off"], L["m_y_w"], ty, blk & 4, blk & 8),
                                   (L["m_wh_off"], L["m_wh_w"], tw, blk & 16, blk & 32)):
        if w == 8:
            v = s8(payload[off])
            if (pos and v > 0) or (neg and v < 0):
                v = 0
            out[off] = max(-127, min(127, v + take)) & 0xFF
        elif w == 16:
            v = 0 if (pos and neg) else payload[off] | (payload[off + 1] << 8)
            v = (v + take) & 0xFFFF
            out[off], out[off + 1] = v & 0xFF, v >> 8
    if p12:
        xo, yo = L["m_x_off"], L["m_y_off"]
        x = 0 if (blk & 3) == 3 else payload[xo] | ((payload[xo + 1] & 0x0F) << 8)
        y = 0 if (blk & 12) == 12 else (payload[yo] >> 4) | (payload[yo + 1] << 4)
        x = (x + tx) & 0xFFF
        y = (y + ty) & 0xFFF
        out[xo] = x & 0xFF
        out[xo + 1] = (out[xo + 1] & 0xF0) | (x >> 8)
        out[yo] = (out[yo] & 0x0F) | ((y & 0x0F) << 4)
        out[yo + 1] = y >> 4
    if L.get("m_pan_ok"):                               # horizontal scroll: never blocked
        off = L["m_pan_off"]
        out[off] = max(-127, min(127, s8(payload[off]) + tp)) & 0xFF
    return bytes(out)


def mouse_setup(layout):
    r = Rewrite()
    for k, v in layout.items():
        r.u.set(k, v)
    return r


def mouse_apply(r, tx=0, ty=0, tw=0, bset=0, bclr=0, blk=0, tp=0):
    r.u.set("take_pan", tp & 0xFF)
    r.u.set("take_x", tx & 0xFFFF)
    r.u.set("take_y", ty & 0xFFFF)
    r.u.set("take_wh", tw & 0xFFFF)
    r.u.set("btn_set", bset)
    r.u.set("btn_clr", bclr)
    r.u.set("axis_block", blk)


@pytest.mark.parametrize("name", list(M_LAYOUTS))
def test_mouse_random_against_model(name):
    layout, length = M_LAYOUTS[name]
    rng = random.Random("mouse " + name)
    r = mouse_setup(layout)
    wide = layout["m_x_w"] != 8
    for n in range(300):
        payload = bytearray(rng.randrange(256) for _ in range(length))
        if n % 5 == 0:                                  # the ends of the range
            payload = bytearray(rng.choice([0x00, 0xFF, 0x7F, 0x80, 0x0F, 0xF0]) for _ in range(length))
        if layout.get("m_id"):
            payload[0] = layout["m_id"] if rng.random() < 0.85 else layout["m_id"] + 1
        lim = TAKE_MAX[layout["m_x_w"]]
        lw = TAKE_MAX[layout["m_wh_w"]]
        tx = rng.choice([0, lim, -lim, 1, -1, rng.randint(-lim, lim)])
        ty = rng.choice([0, lim, -lim, 1, -1, rng.randint(-lim, lim)])
        tw = rng.choice([0, 0, 1, -1, rng.randint(-lw, lw)])
        # a block of one direction is only applied to 8-bit fields
        blk = rng.choice([0, 0, 0, 3, 12, 15] if wide else [0, 0, 0, 1, 2, 3, 4, 8, 12, 5, 10, 15])
        blk |= rng.choice([0, 0, 16, 32, 48]) if layout["m_wh_w"] == 8 else rng.choice([0, 0, 48])
        bset, bclr = rng.randrange(32), rng.randrange(32)
        tp = rng.choice([0, 0, 1, -1, 127, -127, rng.randint(-127, 127)])
        mouse_apply(r, tx, ty, tw, bset, bclr, blk, tp)
        got = r.packet(rng.choice([uc.DATA0, uc.DATA1]), payload, kind=2, gap=n % 3 != 0)
        want = mouse_model(layout, payload, tx, ty, tw, bset, bclr, blk, tp)
        assert got == want, (name, bytes(payload).hex(), tx, ty, tw, bset, bclr, blk, tp,
                             got.hex(), want.hex())


def test_packed12_x_and_y_do_not_touch_each_other():
    """The two fields share a byte.  A carry out of X's top must not reach Y, and what is
    added to Y must not change X: every pair of ends of the range, for both."""
    r = mouse_setup(M_P12)
    ends = [0x000, 0x001, 0x00F, 0x010, 0x0FF, 0x100, 0x7FF, 0x800, 0xF00, 0xFF0, 0xFFF]
    takes = [0, 1, -1, 15, 16, -16, 255, 256, -256, 1023, -1023]
    for x in ends:
        for y in ends:
            payload = bytes([0xA5, x & 0xFF, (x >> 8) | ((y & 0x0F) << 4), y >> 4, 0x11])
            for tx in takes:
                for ty in (takes[(ends.index(y) + takes.index(tx)) % len(takes)], 0):
                    mouse_apply(r, tx, ty)
                    got = r.packet(uc.DATA0, payload, kind=2)
                    gx = got[1] | ((got[2] & 0x0F) << 8)
                    gy = (got[2] >> 4) | (got[3] << 4)
                    assert gx == (x + tx) & 0xFFF, (hex(x), hex(y), tx, ty, got.hex())
                    assert gy == (y + ty) & 0xFFF, (hex(x), hex(y), tx, ty, got.hex())
                    assert got[0] == 0xA5 and got[4] == 0x11


def test_twelve_bit_only_as_the_packed_pair():
    """Width 12 on one axis alone is not a layout that is understood: that axis is left as
    it is."""
    odd = dict(M_P12, m_y_w=8, m_y_off=3)
    r = mouse_setup(odd)
    payload = bytes([0, 0x34, 0x12, 0x05, 0])
    mouse_apply(r, 100, 7)
    assert r.packet(uc.DATA0, payload, kind=2) == bytes([0, 0x34, 0x12, 0x0C, 0])


def test_horizontal_scroll_byte():
    """What is added to the horizontal scroll byte stops at +-127, is not held back by a
    lock on the wheel, and a mouse without the field has nothing changed at that byte."""
    r = mouse_setup(M_16_PAN)
    base = bytes([0, 1, 0, 2, 0, 3])
    for own, tp in [(0, 5), (0, -5), (100, 100), (-100, -100), (127, 1), (-127, -1), (-128, 127),
                    (50, -127), (0x7F, -0x7F), (0, 0)]:
        for blk in (0, 16, 32, 48):                     # wheel locked up, down, both
            mouse_apply(r, tw=1, tp=tp, blk=blk)
            got = r.packet(uc.DATA1, base + bytes([own & 0xFF]), kind=2)
            assert s8(got[6]) == max(-127, min(127, own + tp)), (own, tp, blk, got.hex())
            assert got[:5] == base[:5]
    r = mouse_setup(dict(M_16, m_pan_off=6))            # the field is not there
    mouse_apply(r, tp=9)
    assert r.packet(uc.DATA0, base + b"\x07", kind=2) == base + b"\x07"


@pytest.mark.parametrize("gap", [True, False])
def test_scroll_byte_followed_by_another_byte(gap):
    """Only the scroll byte gets the scroll count: the byte behind it is the wheel's."""
    r = mouse_setup(M_BOOT_PAN_MID)
    mouse_apply(r, tp=5)
    assert r.packet(uc.DATA0, bytes([0, 0, 0, 0x10, 0x20]), kind=2, gap=gap) == bytes([0, 0, 0, 0x15, 0x20])
    mouse_apply(r, tp=5, tw=-3)
    assert r.packet(uc.DATA1, bytes([0, 0, 0, 0x10, 0x20]), kind=2, gap=gap) == bytes([0, 0, 0, 0x15, 0x1D])
    mouse_apply(r, tw=7)
    assert r.packet(uc.DATA0, bytes([0, 0, 0, 0x10, 0x20]), kind=2, gap=gap) == bytes([0, 0, 0, 0x10, 0x27])


@pytest.mark.parametrize("gap", [True, False])
def test_too_long_report_with_its_last_expected_byte_changed(gap):
    """The change is in the last byte the relay expects, and the report is longer than
    that: the packet must not reach the host looking valid.  Back to back is the tight
    case, the flag that says "this packet was changed" is set only two clocks later."""
    r = mouse_setup(M_BOOT)
    mouse_apply(r, tw=1)
    for actual in (5, 6, 9):
        r.packet(uc.DATA0, bytes(actual), kind=2, length=4, gap=gap)
        out = bytes(r.out)
        assert out[4] == 1, out.hex()                   # the wheel byte was changed
        assert out != uc.data(uc.DATA0, out[1:-2]), (actual, out.hex())
    # the right length: changed, and the CRC is right (checked inside packet)
    assert r.packet(uc.DATA1, bytes(4), kind=2, gap=gap) == bytes([0, 0, 0, 1])
    # nothing to change: any length leaves exactly as it came
    mouse_apply(r)
    for actual in (3, 4, 5, 9):
        r.packet(uc.DATA0, bytes(range(actual)), kind=2, length=4, gap=gap)
        assert bytes(r.out) == uc.data(uc.DATA0, bytes(range(actual))), actual
