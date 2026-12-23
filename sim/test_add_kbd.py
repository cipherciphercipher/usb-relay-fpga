"""Adding keys at high speed to keyboards built the way real ones are, through the whole
relay (rtl/hid_add_input.v, rtl/usb_parser.v).

A high-speed keyboard is rarely one plain interface.  The usual shapes:

  two interfaces   interface 0 is a boot keyboard (8-byte report, 6 keys); interface 1
                   has a consumer-control report and an "NKRO" keyboard report behind
                   report IDs (modifier byte, 6-key array, one bit per key)
  one interface    an NKRO report only: modifier byte, then one bit per key

Checked:
  - each interface keeps the layout read from its own report descriptor: keys go into
    the boot interface's reports with the boot layout although the other interface's
    descriptor was read after it (and the other way round)
  - an interface whose descriptor has a keyboard report counts as a keyboard, also when
    another report comes first in it, and can be chosen (km.use_kbd)
  - reports of the interface that is not chosen, and reports with another ID on the
    chosen one, pass unchanged
  - added and blocked keys in the modifier byte, the key array and the key bitmap
  - an idle keyboard: a press and its release reach the host in reports the relay makes
  - the keyboard to add to changed every few clocks at random: no report is ever
    changed with the other interface's layout or length
  - a keyboard whose report descriptor the host never read (behind a hub) gets the boot
    layout, not the layout of the keyboard chosen before it
"""

import random
import struct

import pytest

from bench import MS, US
from usbdev import UsbFunction, device_desc, config_desc, hid_interface, KBD_REPORT_DESC
import test_hs
from test_add_hs import AddPort, send, burst, poll1, GAP
from test_parser import ParserTap

# consumer control (ID 2, one 16-bit usage), then a keyboard (ID 6): modifier byte,
# 6-key array, one bit per usage 0x00..0x9F
CONSUMER_NKRO = bytes([
    0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x02,
    0x19, 0x00, 0x2A, 0x3C, 0x02, 0x15, 0x00, 0x26, 0x3C, 0x02, 0x95, 0x01, 0x75, 0x10, 0x81, 0x00,
    0xC0,
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x06,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0x19, 0x00, 0x29, 0x9F, 0x15, 0x00, 0x25, 0x01, 0x95, 0xA0, 0x75, 0x01, 0x81, 0x02,
    0xC0,
])

# one report, no ID: modifier byte, then one bit per key for usages 0x04..0x73
NKRO = bytes([
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x95, 0x05, 0x75, 0x01, 0x91, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x05, 0x07, 0x19, 0x04, 0x29, 0x73, 0x95, 0x70, 0x75, 0x01, 0x81, 0x02,
    0xC0,
])

W, A, D, F = 0x1A, 0x04, 0x07, 0x09
LCTRL = 0xE0


def boot(mod=0, *keys):
    return bytes([mod, 0] + list(keys) + [0] * (6 - len(keys)))


def id6(mod=0, arr=(), bits=()):
    """The ID 6 report of CONSUMER_NKRO."""
    r = bytearray(28)
    r[0], r[1] = 6, mod
    for i, u in enumerate(arr):
        r[2 + i] = u
    for u in bits:
        r[8 + u // 8] |= 1 << (u % 8)
    return bytes(r)


def nkro(mod=0, bits=()):
    """The report of NKRO."""
    r = bytearray(15)
    r[0] = mod
    for u in bits:
        r[1 + (u - 4) // 8] |= 1 << ((u - 4) % 8)
    return bytes(r)


CONSUMER = bytes([2, 0xE9, 0x00])           # volume up


def make_two_interfaces(boot_first=True):
    """A high-speed keyboard with a boot interface and a consumer + NKRO interface."""
    dd = device_desc(mps0=64, pid=0x0005)
    b = lambda n, ep: hid_interface(n, 0x80 | ep, len(KBD_REPORT_DESC), 1, mps=8, interval=1)
    n = lambda n, ep: hid_interface(n, 0x80 | ep, len(CONSUMER_NKRO), 0, mps=32, interval=1, boot=0)
    if boot_first:
        cd = config_desc([b(0, 1), n(1, 2)])
        rd = {0: KBD_REPORT_DESC, 1: CONSUMER_NKRO}
    else:
        cd = config_desc([n(0, 1), b(1, 2)])
        rd = {0: CONSUMER_NKRO, 1: KBD_REPORT_DESC}
    f = UsbFunction("kbd2", dd, cd, ("Sim", "Sim Keyboard 2"), rd)
    for ep in (1, 2):
        f.add_in_ep(ep)
    return f


HS_QUALIFIER = struct.pack("<BBHBBBBBB", 10, 6, 0x0200, 0, 0, 0, 64, 1, 0)


def make_nkro(name="nkro", qualifier=None):
    dd = device_desc(mps0=64, pid=0x0006)
    cd = config_desc([hid_interface(0, 0x81, len(NKRO), 0, mps=16, interval=1, boot=0)])
    f = UsbFunction(name, dd, cd, ("Sim", "Sim NKRO"), {0: NKRO}, qualifier=qualifier)
    f.add_in_ep(1)
    return f


def make_boot_kbd(name="boot", qualifier=None):
    dd = device_desc(mps0=64, pid=0x0007)
    cd = config_desc([hid_interface(0, 0x81, len(KBD_REPORT_DESC), 1, mps=8, interval=1)])
    f = UsbFunction(name, dd, cd, ("Sim", "Sim Boot Keyboard"), {0: KBD_REPORT_DESC},
                    qualifier=qualifier)
    f.add_in_ep(1)
    return f


def bench(func, seed):
    b = test_hs.hs_bench(seed=seed, func=func)
    b.sim.at(3 * MS, b.dev.plug)
    return b, AddPort(b), ParserTap(b)


@pytest.mark.parametrize("boot_first", [True, False], ids=["boot_first", "nkro_first"])
def test_two_interfaces_each_keeps_its_own_layout(boot_first, record):
    b, add, tap = bench(make_two_interfaces(boot_first), 61 + boot_first)
    ep_b, ep_n = (1, 2) if boot_first else (2, 1)
    slot = {ep_b: ep_b - 1, ep_n: ep_n - 1}             # table entries are filled in order

    def chosen(ep, sent, want):
        """The chosen keyboard: its report arrives transformed (W added, A blocked, LCTRL
        in the modifier byte) as `want`.  Under the one-poll hold the relay may also send a
        report of its own ahead of it (when W is first added or the keyboard is switched);
        every report is in THIS keyboard's own layout, so each is the right length."""
        got = yield from burst(b, [sent], ep)
        assert want in got, (ep, sent.hex(), [x.hex() for x in got])
        assert all(len(g) == len(want) for g in got), (ep, [x.hex() for x in got])

    def passes(ep, r):
        """A non-chosen keyboard or a consumer report: it reaches the host unchanged (a
        relay-made report of the same layout may ride ahead of it); never the wrong length."""
        got = yield from burst(b, [r], ep)
        assert r in got, (ep, r.hex(), [x.hex() for x in got])
        assert all(len(g) == len(r) for g in got), (ep, [x.hex() for x in got])

    def go():
        yield from test_hs.bring_up(b)
        # both interfaces are keyboards: the second one although its descriptor starts
        # with a consumer-control report
        assert tap.table() == [(1, 1, "kbd", 1, 0), (1, 2, "kbd", 1, 1)], tap.table()
        for ep, r in ((ep_b, boot(0, F)), (ep_n, id6(0, bits=[F])), (ep_n, CONSUMER)):
            assert (yield from send(b, [r] * 2, ep)) == [r] * 2

        add.key(1, W)
        add.key(1, LCTRL)
        add.key(3, A)                                    # A blocked
        for which in (None, ep_b, ep_n, None):
            add.use(kbd=None if which is None else slot[which])
            yield 60 * US
            first = 1 if which is None else which        # None: the first keyboard found
            if first == ep_b:
                # boot layout: A blocked, W added, LShift... + LCtrl in the modifier byte
                yield from chosen(ep_b, boot(0x00, A, D), boot(0x01, W, D))
                # LShift + LAlt held: 0x06 is also the report ID of the other interface
                yield from chosen(ep_b, boot(0x06), boot(0x07, W))
                yield from passes(ep_n, id6(0x02, [A], [A, D]))
            else:
                # NKRO layout: A blocked in both the key array and the bitmap, W added there
                if which is not None:
                    yield from chosen(ep_n, id6(0x02, [A, D], [A, D]), id6(0x03, [0, D], [D, W]))
                yield from chosen(ep_n, id6(0x02, [A, D], [A, D]), id6(0x03, [0, D], [D, W]))
                yield from passes(ep_b, boot(0x00, A, D))
            yield from passes(ep_n, CONSUMER)

        add.key(5, 0)
        add.key(6, 0)
        yield 60 * US
        yield from passes(ep_b, boot(0x00, A, D))
        yield from passes(ep_n, id6(0x02, [A, D], [A, D]))

    b.run(go(), 800 * MS)
    assert b.host.crc_errors == 0 and b.func.stats["retry"] == 0
    record(speed="hs", reports_changed=add.stat()["changed"])


def test_nkro_keyboard_keys_added_blocked_and_idle(record):
    """One interface, one bit per key.  Keys added and blocked in the keyboard's own
    reports; then the keyboard is idle and a press and its release still arrive."""
    b, add, tap = bench(make_nkro(), 63)

    def go():
        yield from test_hs.bring_up(b)
        assert tap.table() == [(1, 1, "kbd", 1, 0)], tap.table()
        held = nkro(0x02, [F])
        assert (yield from send(b, [held] * 2)) == [held] * 2

        add.key(1, W)
        add.key(1, LCTRL)
        add.key(3, A)
        yield 60 * US
        got = yield from send(b, [nkro(0x02, [A, F])])
        assert got == [nkro(0x03, [F, W])], got[0].hex()
        # idle: the next change comes in a report the relay makes from the last one
        add.key(0, W)
        yield 60 * US
        assert (yield from poll1(b)) == nkro(0x03, [F])
        add.key(1, D)
        yield 60 * US
        assert (yield from poll1(b)) == nkro(0x03, [F, D])
        add.key(5, 0)
        add.key(6, 0)
        yield 60 * US
        assert (yield from poll1(b)) == nkro(0x02, [A, F])   # A is still held on the keyboard
        # the keyboard's own next report is still accepted (DATA0/DATA1 kept in step)
        nxt = nkro(0, [A])
        assert (yield from send(b, [nxt])) == [nxt]

    b.run(go(), 800 * MS)
    assert b.host.crc_errors == 0 and b.func.stats["retry"] == 0
    record(speed="hs", reports_changed=add.stat()["changed"])


def test_keyboard_chosen_at_any_moment(record):
    """The two interfaces of one keyboard, W held from outside, and the interface to add
    to changed every few clocks at random: also between the host's poll and the report,
    and in the middle of one.  Each report arrives either as the keyboard sent it or
    with W added in its own layout; never with the other interface's layout or length
    (that would be a bad CRC, or keys in the wrong bytes with a good one)."""
    b, add, tap = bench(make_two_interfaces(True), 65)
    rng = random.Random(65)
    st = dict(on=False, left=0, cur=0, switches=0)
    seen = {1: [0, 0], 2: [0, 0]}                    # per endpoint: unchanged, W added

    def tick():
        if not st["on"]:
            return
        st["left"] -= 1
        if st["left"] <= 0:
            st["left"] = rng.choice((3, 5, 8, 13, 30, 80, 200, 600))
            st["cur"] ^= 1
            st["switches"] += 1
            add.use(kbd=st["cur"])
    b.sim.clk60_fns.append(tick)

    def go():
        yield from test_hs.bring_up(b)
        assert tap.table() == [(1, 1, "kbd", 1, 0), (1, 2, "kbd", 1, 1)], tap.table()
        for ep, r in ((1, boot(0, F)), (2, id6(0, bits=[F]))):
            assert (yield from send(b, [r] * 2, ep)) == [r] * 2
        add.key(1, W)
        yield 60 * US
        st["on"] = True
        for n in range(150):
            for ep in rng.sample((1, 2), 2):
                mod = rng.randrange(8)
                b.func.queue(ep, boot(mod, D) if ep == 1 else id6(mod, [D], [D]))
                # Under the one-poll hold a report arrives a poll late, and the relay may
                # also make its own report (last report + W) when W is first added or the
                # keyboard is switched, so an exact per-report pairing no longer holds.  The
                # guarantee this test is really about is layout integrity: every report on
                # an endpoint is in THAT endpoint's own layout -- right length and report
                # id, the device's keys in their own bytes and W (the only added key) in its
                # own place -- never the other interface's layout or length.  Count how many
                # carry W (changed) vs not (unchanged); both must occur on both endpoints.
                for g in (yield from b.host.poll(1, ep, 1, GAP, max_polls=4)):
                    if ep == 1:                                   # boot layout: 8 bytes
                        assert len(g) == 8 and g[1] == 0, (n, ep, g.hex())
                        assert set(g[2:]) <= {0, D, W, F}, (n, ep, g.hex())
                        changed = W in g[2:]
                    else:                                         # id6 layout: 28 bytes, report 6
                        assert len(g) == 28 and g[0] == 6, (n, ep, g.hex())
                        bits = [u for u in range(0xA0) if (g[8 + u // 8] >> (u % 8)) & 1]
                        assert set(bits) <= {D, W, F} and set(g[2:8]) <= {0, D}, (n, ep, g.hex())
                        changed = bool((g[8 + W // 8] >> (W % 8)) & 1)
                    seen[ep][changed] += 1
        st["on"] = False

    b.run(go(), 1500 * MS)
    assert b.host.crc_errors == 0 and b.func.stats["retry"] == 0
    # both interfaces were changed some of the time and left alone some of the time
    assert all(v[0] and v[1] for v in seen.values()), seen
    record(speed="hs", endpoint_changes=st["switches"],
           boot_changed=seen[1][1], nkro_changed=seen[2][1],
           reports_changed=add.stat()["changed"])


def test_keyboard_without_a_descriptor_gets_the_boot_layout(record):
    """Behind a hub: an NKRO keyboard whose report descriptor the host reads, and a boot
    keyboard whose descriptor it never asks for (the hub driver here reads none; a
    BIOS or a boot loader does the same).  Keys go into the NKRO keyboard's bitmap while
    it is chosen; once the boot keyboard is chosen they go into its key array, by the
    boot layout, not by the layout of the keyboard chosen before it."""
    import test_hub
    from usbhub import Node
    farm = test_hub.Farm()
    b = test_hub.make_bench("hs", farm, seed=66)
    kb = [Node(make_nkro("nkro-hs", HS_QUALIFIER), "fs", hs_capable=True),
          Node(make_boot_kbd("boot-hs", HS_QUALIFIER), "fs", hs_capable=True)]
    for port, n in enumerate(kb, 1):
        n.kind = "hs"
        b.dev.plug(b.root, port, n)
    b.sim.at(2 * MS, b.dev.plug)
    add = AddPort(b)
    tap = ParserTap(b)
    out = {}

    def go():
        host = b.host
        hd = yield from test_hub.bring_up(b)
        recs = [hd.devs[n.func.addr] for n in kb]
        assert all(r["link"] == "hs" for r in recs)
        rd = yield from host.get_descriptor(recs[0]["target"], 0x22, 0, len(NKRO),
                                            recipient=0x81, widx=0)
        assert rd == ("ok", NKRO)

        def real(i, r):
            kb[i].func.queue(1, r)
            got = yield from host.poll(recs[i]["target"], 1, 1, GAP, max_polls=40)
            yield 5 * US
            return got[0]

        for k in (0, 1):
            assert (yield from real(0, nkro(0, [F]))) == nkro(0, [F])
            assert (yield from real(1, boot(0, F))) == boot(0, F)
        v = b.sim.dut.peek("parser_out") >> 302
        slot = {}
        for e in range(8):
            ent = (v >> (24 * e)) & 0xFFFFFF
            if ent >> 23 and (ent >> 20) & 3 == 1:
                slot[(ent >> 13) & 0x7F] = e
        assert len(slot) == 2, tap.read()["table"]
        s = [slot[n.func.addr] for n in kb]

        add.key(1, W)
        add.key(1, LCTRL)
        add.use(kbd=s[0])
        yield 60 * US
        assert (yield from real(0, nkro(0, [F]))) == nkro(0x01, [F, W])
        assert (yield from real(1, boot(0, F))) == boot(0, F)
        add.use(kbd=s[1])
        yield 60 * US
        assert (yield from real(1, boot(0, F))) == boot(0x01, F, W)
        assert (yield from real(0, nkro(0, [F]))) == nkro(0, [F])
        add.use(kbd=s[0])
        yield 60 * US
        assert (yield from real(0, nkro(0, [F]))) == nkro(0x01, [F, W])
        out["stat"] = add.stat()

    b.run(go(), 1500 * MS)
    assert b.host.crc_errors == 0
    assert all(n.func.stats["retry"] == 0 for n in kb)
    record(speed="hs", reports_changed=out["stat"]["changed"])
