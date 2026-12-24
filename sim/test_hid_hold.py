"""hid_hold on its own: every HID report is held and reaches the host one poll later.

A host and a device are played from Python at packet level, byte by byte on the module's
two streams, the way the PHYs deliver them.  Both keep their data toggle like real ones:
the host only accepts a report with the toggle it expects, the device only moves on to
its next report when it has seen an ACK.

Checked:
  - a report reaches the host on the next poll, byte for byte, with a right CRC
  - every IN token goes to the device; the host's ACK never does; the relay ACKs the
    device itself
  - every report reaches the host exactly once and in order, whatever is lost or damaged
    on either side
  - with input to add and nothing from the device, the relay makes a report from the
    last one sent; what it adds is counted exactly once (the m_start / m_ack / m_hold /
    m_lost cycle of hid_add_state, modelled here)
  - reports with another report ID, longer than 64 bytes, or on endpoints that are not
    in the table are not changed; endpoints that are neither mouse nor keyboard are not held
  - behind a hub (split transactions): the same, without a host ACK

hid_hs_rewrite, which puts the added input into the bytes, is not in this test: see
test_hid_rewrite.py for it alone and test_add_hs.py for the whole relay.
"""

import random
import struct

import pytest

import usbcodec as uc
from unit_sim import Unit

INPUTS = ("en", "ep_table", "sel_m", "sel_k", "m_id", "k_id", "m_btn_off", "m_btn_n",
          "m_x_off", "m_y_off", "m_p12",
          "add_moving", "add_empty", "m_want", "k_want", "btn_set", "btn_clr", "key_add", "key_blk")
STROBES = ("rst", "h_sop", "h_valid", "h_data", "d_sop", "d_valid", "d_data", "d_eop", "d_err")
OUTPUTS = ("s_sop", "s_valid", "s_data", "s_eop", "s_err", "go", "go_kind", "go_len",
           "ov_btn_set", "ov_btn_clr", "ov_key_add", "ov_key_blk", "h_sop_o", "h_data_o",
           "m_start", "m_ack", "m_lost", "m_hold", "ev_start", "ev_byte", "ev_commit",
           "ev_mod", "ev_made", "ev_add", "ev_slot", "m_slot", "m_have_o", "n_changed", "n_lost")

KBD, MOUSE, OTHER = 1, 2, 3
D0, D1, MD = uc.pid_byte(uc.DATA0), uc.pid_byte(uc.DATA1), uc.pid_byte(uc.MDATA)
ACK, NAK, STALL, NYET = (uc.pid_byte(p) for p in (uc.ACK, uc.NAK, uc.STALL, uc.NYET))
IN = uc.pid_byte(uc.IN)
HUB = 2                                 # address of the hub in the split tests


def entry(kind, addr, ep, ifn=0):
    return (1 << 23) | (1 << 22) | (kind << 20) | (addr << 13) | (ep << 9) | ifn


def mouse(btn, x, y, wheel=0):
    return struct.pack("<Bhhb", btn, x, y, wheel)


class Ep:
    """One interrupt IN endpoint: what the device has to send and what the host took."""

    def __init__(self, kind, addr, ep):
        self.kind, self.addr, self.ep = kind, addr, ep
        self.q = []                     # device: reports still to send
        self.d_tog = 0                  # device: next is DATA1
        self.h_tog = 0                  # host: expects DATA1
        self.got = []                   # host: reports accepted, as dicts
        self.hub_sent = False           # split: the hub handed its report over
        self.mp8 = 0                    # its descriptor allows 8 bytes at most


class Hold:
    def __init__(self, eps=None, **cfg):
        self.u = u = Unit("hid_hold", ["rtl/hid_hold.v"], INPUTS, STROBES, OUTPUTS)
        self.eps = eps if eps is not None else [Ep(MOUSE, 5, 1)]
        for n in INPUTS:
            u.set(n, 0)
        u.set("m_btn_n", 5)
        u.set("m_x_off", 1)                 # mouse(): buttons, X and Y of 16 bits, wheel
        u.set("m_y_off", 3)
        for k, v in cfg.items():
            u.set(k, v)
        self.table()
        self.n = 0
        self.cur = None
        self.to_host = []               # packets on the device -> host stream
        self.to_dev = []                # (pid byte, the relay's own) starting host -> device
        self.commits = []
        self.t_dsop = 0
        # hid_add_state, as far as the report cycle goes
        self.acc = 0                    # counts waiting
        self.empty = False              # a report with no movement is asked for
        self.take = 0
        self.held = False
        self.out = False                # m_start given, nothing after it yet
        self.marks = []
        self.btn = (0, 0)
        self.limit = 127
        u.clock(rst=1)
        u.set("en", 1)
        self.idle(3)

    def table(self):
        t = 0
        for i, e in enumerate(self.eps):
            t |= (entry(e.kind, e.addr, e.ep, i) | (e.mp8 << 8)) << (24 * i)
        self.u.set("ep_table", t)

    # ---- one clock
    def tick(self, **kw):
        u = self.u
        u.set("add_moving", int(self.acc != 0))
        u.set("add_empty", int(self.empty))
        u.set("m_want", int(self.acc != 0 or self.empty or self.btn != (0, 0)))
        u.settle(**kw)
        if u.get("h_sop_o"):
            self.to_dev.append((u.get("h_data_o"), not kw.get("h_sop")))
        u.clock(**kw)
        self.n += 1
        if u.get("s_sop"):
            assert self.cur is None, "a packet to the host starts inside another"
            self.cur = dict(raw=bytearray([u.get("s_data")]), go=u.get("go"),
                            kind=u.get("go_kind"), len=u.get("go_len"), err=0, t=self.n,
                            take=self.take, slot=u.get("ev_slot"), ours=u.get("ev_start"),
                            btn=(u.get("ov_btn_set"), u.get("ov_btn_clr")),
                            keys=(u.get("ov_key_add"), u.get("ov_key_blk")))
        elif u.get("s_valid"):
            assert self.cur is not None, "a byte to the host outside a packet"
            self.cur["raw"].append(u.get("s_data"))
        if u.get("s_err") and self.cur is not None:
            self.cur["err"] = 1
        if u.get("s_eop") and self.cur is not None:
            self.to_host.append(self.cur)
            self.cur = None
        # the report cycle, as hid_add_state follows it
        st, ak, lo, ho = (u.get(n) for n in ("m_start", "m_ack", "m_lost", "m_hold"))
        assert st + ak + lo + ho <= 1, "two report-cycle strobes at once"
        if st:
            assert not self.out, "m_start twice"
            self.out = True
            self.marks.append("start")
            if not self.held:
                self.take = max(-self.limit, min(self.limit, self.acc))
        elif ho:
            assert self.out, "m_hold without m_start"
            self.out = False
            self.held = True
            self.marks.append("hold")
        elif ak:
            assert self.out or self.held, "m_ack without a take"
            self.out = False
            self.acc -= self.take
            self.take = 0
            self.held = False
            self.empty = False
            self.marks.append("ack")
        elif lo:
            assert self.out, "m_lost without m_start"
            self.out = False
            if not self.held:
                self.take = 0
            self.marks.append("lost")
        if u.get("ev_commit"):
            self.commits.append(dict(slot=u.get("ev_slot"), mod=u.get("ev_mod"),
                                     made=u.get("ev_made"), add=u.get("ev_add")))

    def idle(self, n=1):
        for _ in range(n):
            self.tick()

    def buttons(self, on=0, off=0):
        self.btn = (on, off)
        self.u.set("btn_set", on)
        self.u.set("btn_clr", off)

    # ---- packets
    def host(self, raw):
        """A packet from the host.  True if its start was passed on to the device."""
        n0 = len(self.to_dev)
        self.tick(h_sop=1, h_data=raw[0])
        for b in raw[1:]:
            self.tick(h_valid=1, h_data=b)
        return len(self.to_dev) > n0

    def dev(self, raw, err=False):
        """A packet from the device (or hub)."""
        self.tick(d_sop=1, d_data=raw[0])
        self.t_dsop = self.n
        for b in raw[1:]:
            self.tick(d_valid=1, d_data=b)
        self.idle(2)                                # the PHY reports the end late
        self.tick(d_eop=1, d_err=int(err))

    def settle(self):
        """Run until nothing is going to the host any more."""
        self.idle(6)
        while self.cur is not None:
            self.tick()
        self.idle(3)

    # ---- one IN transaction
    def poll(self, e=None, dev="auto", host="ok", damage=False, our_ack_lost=False):
        """dev: "data" / "nak" / "stall" / "silent"; "auto" = data if it has any.
        host: "ok", "ack_lost" (it took the packet, its ACK did not arrive here) or
        "missed" (the packet did not arrive).  Returns what went to the host:
        ("nak",) ("stall",) ("none",) or ("data", payload, packet, fresh)."""
        e = e or self.eps[0]
        nd, nh = len(self.to_dev), len(self.to_host)
        assert self.host(uc.token(uc.IN, e.addr, e.ep)), "the IN token was not passed on"
        self.idle(4)
        if dev == "auto":
            dev = "data" if e.q else "nak"
        if dev == "data":
            raw = uc.data(uc.DATA1 if e.d_tog else uc.DATA0, e.q[0])
            if damage:
                raw = raw[:1] + bytes([raw[1] ^ 0x40]) + raw[2:]
            self.dev(raw)
        elif dev != "silent":
            self.dev(uc.handshake({"nak": uc.NAK, "stall": uc.STALL}[dev]))
        self.settle()
        own = self.to_dev[nd + 1:]
        assert all(mine and pid == ACK for pid, mine in own) and len(own) <= 1, own
        self.acked = bool(own)
        if own:
            assert dev == "data" and not damage, "the relay ACKed something that was no good report"
            if not our_ack_lost:
                e.q.pop(0)
                e.d_tog ^= 1
        pk = self.to_host[nh:]
        assert len(pk) <= 1, pk
        return self.host_side(e, pk, host)

    def host_side(self, e, pk, host, split=False):
        if not pk:
            return ("none",)
        p = pk[0]
        raw = bytes(p["raw"])
        assert not p["err"]
        if len(raw) == 1:
            return ({NAK: "nak", STALL: "stall", NYET: "nyet"}[raw[0]],)
        assert raw[0] in (D0, D1), raw.hex()
        pay = raw[1:-2]
        assert raw == uc.data(raw[0] & 15, pay), "bad CRC on a report to the host"
        fresh = False
        if host != "missed":
            fresh = (raw[0] == D1) == bool(e.h_tog)
            if fresh:
                e.h_tog ^= 1
                e.got.append(dict(pay=pay, go=p["go"], take=p["take"] if p["go"] else 0,
                                  btn=p["btn"], keys=p["keys"]))
            if host == "ok" and not split:
                assert not self.host(uc.handshake(uc.ACK)), "the host's ACK reached the device"
                self.idle(3)
        return ("data", pay, p, fresh)

    # ---- behind a hub
    def ss(self, e):
        if e.hub_sent:                              # the hub lets go of what it handed over
            e.q.pop(0)
            e.d_tog ^= 1
            e.hub_sent = False
        assert self.host(uc.split(HUB, 0, 1, 0, 0, 3))
        assert self.host(uc.token(uc.IN, e.addr, e.ep))
        self.idle(6)

    def cs(self, e, hub="auto", host="ok", damage=False, pieces=None):
        nh = len(self.to_host)
        assert self.host(uc.split(HUB, 1, 1, 0, 0, 3))
        assert self.host(uc.token(uc.IN, e.addr, e.ep))
        self.idle(4)
        if hub == "auto":
            hub = "data" if e.q else "nak"
        if hub == "data":
            raw = uc.data(uc.DATA1 if e.d_tog else uc.DATA0, e.q[0])
            if damage:
                raw = raw[:1] + bytes([raw[1] ^ 0x40]) + raw[2:]
            else:
                e.hub_sent = True
            self.dev(raw)
        elif hub == "mdata":                        # first piece of the report
            self.dev(uc.data(uc.MDATA, e.q[0][:pieces]))
        elif hub == "rest":
            e.hub_sent = True
            self.dev(uc.data(uc.DATA1 if e.d_tog else uc.DATA0, e.q[0][pieces:]))
        elif hub != "silent":
            self.dev(uc.handshake({"nak": uc.NAK, "nyet": uc.NYET, "stall": uc.STALL}[hub]))
        self.settle()
        return self.host_side(e, self.to_host[nh:], host, split=True)

    def stat(self):
        return dict(changed=self.u.get("n_changed"), lost=self.u.get("n_lost"))


def pays(e):
    return [g["pay"] for g in e.got]


# ------------------------------------------------------------------------- the basics

def test_report_reaches_the_host_one_poll_later(record):
    h = Hold()
    e = h.eps[0]
    sent = [mouse(i & 7, 10 * i, -i, i % 3) for i in range(1, 9)]
    e.q = list(sent)

    # the first report is stored and ACKed; the host hears NAK
    assert h.poll() == ("nak",)
    assert h.acked and len(e.q) == 7
    late = h.to_host[-1]["t"] - h.t_dsop
    # from then on each poll brings the report before
    for i in range(7):
        r = h.poll()
        assert r[0] == "data" and r[1] == sent[i] and r[3], (i, r)
        assert h.acked
        assert not r[2]["go"]                       # nothing to add: nothing to change
    early = h.to_host[-1]["t"] - h.t_dsop
    # the device has nothing more: the last one still comes, then NAKs pass through
    r = h.poll()
    assert r[0] == "data" and r[1] == sent[7] and not h.acked
    assert h.poll() == ("nak",)
    through = h.to_host[-1]["t"] - h.t_dsop
    assert pays(e) == sent
    assert h.marks == [] and h.stat() == dict(changed=0, lost=0)
    assert [c["mod"] for c in h.commits] == [0] * 8
    # clocks from the start of the device's packet to the start of what the host gets
    assert through == 0 and early == 1
    record(passed_on_clocks=through + 1, held_report_clocks=early + 1, nak_after_report_clocks=late + 1)


def test_idle_device_and_other_traffic_pass_unchanged():
    h = Hold()
    e = h.eps[0]
    for _ in range(3):
        assert h.poll() == ("nak",)
    assert h.poll(dev="stall") == ("stall",)
    assert h.poll(dev="silent") == ("none",)
    # an endpoint that is not in the table: data and ACK go straight through
    n = len(h.to_host)
    assert h.host(uc.token(uc.IN, 9, 1))
    h.idle(3)
    raw = uc.data(uc.DATA0, bytes(range(20)))
    h.dev(raw)
    h.settle()
    assert bytes(h.to_host[n]["raw"]) == raw and not h.to_host[n]["ours"]
    assert h.host(uc.handshake(uc.ACK)), "an ACK for another endpoint was held back"
    # a control transfer of the same device: SETUP, DATA0, and the device's ACK
    assert h.host(uc.token(uc.SETUP, e.addr, 0))
    assert h.host(uc.data(uc.DATA0, bytes([0x80, 6, 0, 1, 0, 0, 18, 0])))
    n = len(h.to_host)
    h.dev(uc.handshake(uc.ACK))
    h.settle()
    assert bytes(h.to_host[n]["raw"]) == bytes([ACK])
    assert len(h.to_dev) == 3 + 1 + 1 + 1 + 1 + 2 and not any(mine for _, mine in h.to_dev)


def test_host_misses_a_report_and_gets_it_again():
    h = Hold()
    e = h.eps[0]
    sent = [mouse(0, i, i) for i in range(1, 7)]
    e.q = list(sent)
    h.poll()
    r = h.poll(host="missed")                       # report 1 went out, the host did not get it
    assert r[1] == sent[0] and h.acked              # report 2 is stored meanwhile
    pid = r[2]["raw"][0]
    r = h.poll(host="missed")                       # the same again; no room for report 3
    assert r[1] == sent[0] and r[2]["raw"][0] == pid and not h.acked
    r = h.poll(host="ack_lost")                     # the host takes it, its ACK is lost
    assert r[1] == sent[0] and r[3] and not h.acked
    r = h.poll()                                    # so it comes once more: the host drops
    assert r[1] == sent[0] and not r[3]             #   the repeat and ACKs it
    while e.q or h.poll()[0] == "data":
        h.poll()
    assert pays(e) == sent


def test_device_misses_our_ack_and_sends_again():
    h = Hold()
    e = h.eps[0]
    sent = [mouse(0, i, i) for i in range(1, 5)]
    e.q = list(sent)
    h.poll(our_ack_lost=True)                       # stored, but the device did not hear the ACK
    r = h.poll()                                    # it sends report 1 again: ACKed, not stored
    assert r[1] == sent[0] and h.acked and len(e.q) == 3
    for _ in range(6):
        h.poll()
    assert pays(e) == sent


def test_damaged_report_is_not_acked():
    h = Hold()
    e = h.eps[0]
    sent = [mouse(0, i, i) for i in range(1, 4)]
    e.q = list(sent)
    assert h.poll(damage=True) == ("nak",) and not h.acked
    h.poll()
    r = h.poll(damage=True)                         # report 1 still goes to the host
    assert r[1] == sent[0] and not h.acked
    for _ in range(5):
        h.poll()
    assert pays(e) == sent


def test_stall_comes_after_what_is_held():
    h = Hold()
    e = h.eps[0]
    e.q = [mouse(1, 2, 3)]
    h.poll()
    assert h.poll(dev="stall")[0] == "data"
    assert h.poll(dev="stall") == ("stall",)


def test_set_configuration_starts_the_endpoint_again():
    h = Hold()
    e = h.eps[0]
    e.q = [mouse(0, 1, 1), mouse(0, 2, 2), mouse(0, 3, 3)]
    h.poll()
    h.poll()                                        # host has report 1 (DATA0), 2 is held
    assert h.host(uc.token(uc.SETUP, e.addr, 0))
    assert h.host(uc.data(uc.DATA0, bytes([0, 9, 1, 0, 0, 0, 0, 0])))
    h.dev(uc.handshake(uc.ACK))
    h.settle()
    e.q, e.d_tog, e.h_tog = [mouse(0, 7, 7), mouse(0, 8, 8)], 0, 0
    assert h.poll() == ("nak",) and h.acked         # nothing left from before
    r = h.poll()
    assert r[1] == mouse(0, 7, 7) and r[2]["raw"][0] == D0 and r[3]
    # CLEAR_FEATURE(ENDPOINT_HALT) on this endpoint does the same; on another it does not
    for ep_addr, cleared in ((0x82, False), (0x81, True)):
        assert h.host(uc.token(uc.SETUP, e.addr, 0))
        assert h.host(uc.data(uc.DATA0, bytes([2, 1, 0, 0, ep_addr, 0, 0, 0])))
        h.dev(uc.handshake(uc.ACK))
        h.settle()
        if cleared:
            e.q, e.d_tog, e.h_tog = [mouse(0, 9, 9)], 0, 0
            assert h.poll() == ("nak",)
            assert h.poll()[1] == mouse(0, 9, 9)
        else:
            assert h.poll()[1] == mouse(0, 8, 8)    # still held, toggles as they were


def test_packets_longer_than_64_bytes_are_left_alone():
    h = Hold(eps=[Ep(KBD, 5, 1)])
    e = h.eps[0]
    big = bytes(range(100, 170))
    e.q = [bytes(range(64)), big]
    assert h.poll() == ("nak",) and h.acked         # 64 bytes: held like any other
    r = h.poll(dev="nak")
    assert r[1] == bytes(range(64))
    assert h.poll() == ("nak",) and not h.acked     # 70 bytes: not stored, not ACKed
    n = len(h.to_host)
    assert h.host(uc.token(uc.IN, e.addr, e.ep))    # from now on it passes through
    h.idle(3)
    h.dev(uc.data(uc.DATA1, big))
    h.settle()
    assert bytes(h.to_host[n]["raw"]) == uc.data(uc.DATA1, big) and not h.to_host[n]["ours"]
    assert h.host(uc.handshake(uc.ACK))


def test_an_endpoint_that_is_neither_mouse_nor_keyboard_passes_straight_through():
    """Nothing is ever added to such an endpoint, so it is not held: the device's packet
    goes to the host as it comes, the host's ACK goes to the device, and the relay sends
    nothing of its own.  The mouse on the same device is held as always."""
    ms, ot = Ep(MOUSE, 5, 1), Ep(OTHER, 5, 2)
    h = Hold(eps=[ms, ot])
    for i, pay in enumerate([bytes(range(64)), bytes([9, 8, 7]), bytes(range(40))]):
        nh, nd = len(h.to_host), len(h.to_dev)
        assert h.host(uc.token(uc.IN, ot.addr, ot.ep))          # the token goes down
        h.idle(3)
        raw = uc.data(uc.DATA1 if i & 1 else uc.DATA0, pay)
        h.dev(raw)
        h.settle()
        assert [bytes(x["raw"]) for x in h.to_host[nh:]] == [raw] and not h.to_host[nh]["ours"]
        assert h.host(uc.handshake(uc.ACK)), "the host's ACK did not reach the device"
        h.settle()
        assert all(not ours for _, ours in h.to_dev[nd:]), h.to_dev[nd:]
    ms.q = [mouse(0, 3, 4)]
    assert h.poll(ms) == ("nak",) and h.acked
    assert h.poll(ms)[1] == mouse(0, 3, 4)


@pytest.mark.parametrize("length", [34, 40, 64])
def test_long_report_on_a_device_with_one_endpoint_is_answered_in_time(length):
    """A mouse whose one endpoint also carries long reports for its own software.  The NAK
    that stands in for a long report does not wait for its end, which would be past the
    host's time-out: it goes out when 33 bytes have come.  The report is kept and handed
    over on the next poll like any other, and short reports are answered at their end."""
    h = Hold()
    e = h.eps[0]
    long_ = bytes([2]) + bytes((7 * j) & 0xFF for j in range(length - 1))
    t = stored_with_nak(h, e, long_)
    assert 33 <= t <= 37, t
    r = h.poll()
    assert r[0] == "data" and r[1] == long_
    short = mouse(0, 5, -5)
    t = stored_with_nak(h, e, short)
    assert t > len(short) + 2, t
    assert h.poll()[1] == short
    assert pays(e) == [long_, short]


@pytest.mark.parametrize("length", [1, 6, 33, 40, 64])
def test_nak_waits_for_the_end_when_the_device_has_other_endpoints(length):
    """With another endpoint on the device the host would send its next packet while the
    long report is still coming, so the NAK waits for the end of the report."""
    ms, kb = Ep(MOUSE, 5, 1), Ep(KBD, 5, 2)
    h = Hold(eps=[ms, kb])
    reps = [bytes((5 * i + j) & 0xFF for j in range(length)) for i in range(1, 4)]
    for rep in reps:
        assert stored_with_nak(h, kb, rep) > length + 2
        handed_over(h, kb, rep)
    assert pays(kb) == reps


@pytest.mark.parametrize("ack_at", ["early", "with_the_end", "one_before", "one_after"])
@pytest.mark.parametrize("waiting", [1, 2])
def test_host_ack_while_the_device_is_still_sending(ack_at, waiting):
    """A short report goes to the host while the device sends a long one, so the host's
    ACK arrives before the device's packet has ended, or in the same clock."""
    h = Hold(eps=[Ep(KBD, 5, 1)])
    e = h.eps[0]
    short, short2, long_ = b"\x01\x02\x03", b"\x04\x05", bytes(range(50, 82))
    e.q = [short, short2, long_] if waiting == 2 else [short, long_]
    h.poll()
    if waiting == 2:
        h.poll(host="missed")                       # two reports waiting here now
    nd, nh = len(h.to_dev), len(h.to_host)
    assert h.host(uc.token(uc.IN, e.addr, e.ep))
    h.idle(4)
    raw = uc.data(uc.DATA1 if e.d_tog else uc.DATA0, e.q[0])
    assert e.q[0] == long_
    ack = dict(h_sop=1, h_data=ACK)
    h.tick(d_sop=1, d_data=raw[0])
    for i, b in enumerate(raw[1:]):
        h.tick(d_valid=1, d_data=b, **(ack if ack_at == "early" and i == 20 else {}))
    h.tick(**(ack if ack_at == "one_before" else {}))
    h.tick()
    h.tick(d_eop=1, **(ack if ack_at == "with_the_end" else {}))
    h.tick(**(ack if ack_at == "one_after" else {}))
    h.settle()
    assert bytes(h.to_host[nh]["raw"]) == uc.data(uc.DATA0, short)
    # The host's ACK stopped here.  If it came before the long report had ended there
    # was room for that one, and it was ACKed; one clock later is too late with two
    # waiting, and the device has to send it again.
    own = h.to_dev[nd + 1:]
    if waiting == 2 and ack_at == "one_after":
        assert own == []
    else:
        assert own == [(ACK, True)]
        e.q.pop(0)
        e.d_tog ^= 1
    e.h_tog ^= 1
    got = []
    for _ in range(4):
        r = h.poll()
        if r[0] == "data":
            got.append(r[1])
    assert got == ([short2, long_] if waiting == 2 else [long_]) and not e.q


# ------------------------------------------------------------------------- adding input

def test_made_report_when_the_device_is_idle():
    h = Hold()
    e = h.eps[0]
    h.acc = 300                                     # counts to add; 127 fit in one report
    assert h.poll() == ("nak",)                     # no report yet to make one from
    e.q = [mouse(0b101, 40, -40, 1)]
    h.poll()
    r = h.poll()                                    # the mouse's own report carries the first
    assert r[1] == mouse(0b101, 40, -40, 1) and r[2]["go"] and r[2]["kind"] == MOUSE
    assert r[2]["len"] == 6 and h.acc == 173
    r = h.poll()                                    # idle: made from the last one, buttons kept
    assert r[1] == mouse(0b101, 0, 0, 0) and r[2]["go"] and r[3]
    r = h.poll(host="missed")                       # the same take goes again
    assert r[1] == mouse(0b101, 0, 0, 0) and h.acc == 46 and h.take == 46
    e.q = [mouse(0, 5, 5)]
    r = h.poll(host="ack_lost")                     # the made one first, also now that the
    assert r[1] == mouse(0b101, 0, 0, 0) and r[3]   #   mouse has a report of its own
    assert h.take == 46 and h.held and h.acked
    r = h.poll()                                    # once more (the host drops it), then on
    assert r[1] == mouse(0b101, 0, 0, 0) and not r[3]
    assert h.acc == 0 and not h.held
    r = h.poll()
    assert r[1] == mouse(0, 5, 5) and not r[2]["go"]
    assert h.poll() == ("nak",)
    assert sum(g["take"] for g in e.got) == 300
    assert [c["made"] for c in h.commits] == [0, 1, 1, 0]
    assert h.stat() == dict(changed=3, lost=2)


def test_buttons_reach_the_host_without_a_report_from_the_mouse():
    h = Hold()
    e = h.eps[0]
    e.q = [mouse(0b010, 3, 3)]
    h.poll()
    h.poll()
    assert h.poll() == ("nak",)
    h.buttons(on=0b001)                             # press: one made report, then quiet
    r = h.poll()
    assert r[1] == mouse(0b010, 0, 0) and r[2]["go"] and r[2]["btn"] == (1, 0)
    assert h.poll() == ("nak",)                     # (the pressed button keeps m_want up)
    h.buttons()                                     # release: one more
    r = h.poll()
    assert r[1] == mouse(0b010, 0, 0) and r[2]["go"] and r[2]["btn"] == (0, 0)
    assert h.poll() == ("nak",)
    assert h.marks.count("start") == h.marks.count("ack") == 2


def test_a_report_with_no_movement_when_asked_for():
    """One report with no movement in place of the mouse's NAK, made from the mouse's last
    report (its buttons kept); then quiet again.  A lost ACK repeats it, like any made
    report."""
    h = Hold()
    e = h.eps[0]
    h.empty = True
    assert h.poll() == ("nak",)                     # no report yet to make one from
    assert h.empty
    h.empty = False
    e.q = [mouse(0b100, 9, -9)]
    h.poll()
    h.poll()
    assert h.poll() == ("nak",)
    n0 = len(h.commits)
    h.empty = True
    r = h.poll()
    assert r[1] == mouse(0b100, 0, 0) and r[2]["go"] and r[3]
    assert not h.empty and h.take == 0
    assert h.poll() == ("nak",)                     # once
    h.empty = True
    r = h.poll(host="ack_lost")
    assert r[1] == mouse(0b100, 0, 0) and r[3]
    r = h.poll()                                    # the same one again; the host drops it
    assert r[1] == mouse(0b100, 0, 0) and not r[3]
    assert not h.empty
    assert h.poll() == ("nak",)
    assert [c["made"] for c in h.commits[n0:]] == [1, 1]
    assert h.stat()["lost"] == 1                    # the one whose ACK did not arrive


def test_a_report_of_the_mouse_uses_the_request_up():
    """With a report of the mouse's own on its way there is no report made in front of it
    and none after it: the request went with the mouse's report, which is not changed."""
    h = Hold()
    e = h.eps[0]
    e.q = [mouse(0b001, 1, 1)]
    h.poll()
    h.poll()
    assert h.poll() == ("nak",)
    h.empty = True
    e.q = [mouse(0b001, 4, -6)]
    got = []
    for _ in range(4):
        r = h.poll()
        if r[0] == "data":
            got.append(r[1])
    assert got == [mouse(0b001, 4, -6)]
    assert not h.empty


def beat_run(h, every, reports=70, step=5):
    """A mouse that answers one poll in `every`, polled in every microframe, moving fast
    enough (`step` counts a report) for its rhythm to be learned.  Returns the microframe
    of the last report the host took."""
    e = h.eps[0]
    last = None
    for i in range(reports * every + 2):    # (+2: the last report is taken a poll later)
        h.host(uc.sof(i >> 3))
        h.idle(4)
        if i % every == 0 and i < reports * every:
            e.q = [mouse(0, step, 0)]
        if h.poll()[0] == "data":
            last = i
    return last, reports * every + 2


@pytest.mark.parametrize("every", [1, 2, 4, 8, 16])
def test_made_reports_keep_the_beat_of_the_mouse(every):
    """A mouse set to a lower rate answers every 2nd, 4th, 8th or 16th poll.  With that
    mouse still, the reports made for added movement land on the same beat, not on
    whichever poll comes first."""
    h = Hold()
    e = h.eps[0]
    last, nxt = beat_run(h, every)
    base = last + 70 * every                # some microframes with the mouse still
    for i in range(nxt, base + 3):          # (base + 3: off the beat, unless it is 1)
        h.host(uc.sof(i >> 3))
        h.idle(4)
        assert h.poll() == ("nak",)
    h.acc = 300                             # three reports: 127, 127, 46
    made = []
    for i in range(base + 3, base + 3 + 5 * every):
        h.host(uc.sof(i >> 3))
        h.idle(4)
        r = h.poll()
        if r[0] == "data":
            made.append(i)
    assert len(made) == 3 and h.acc == 0
    assert all((i - last) % every == 0 for i in made), (last, made)
    assert [b - a for a, b in zip(made, made[1:])] == [every, every]
    assert sum(g["take"] for g in e.got) == 300


def test_the_beat_follows_a_mouse_whose_rate_changes():
    """Set faster, the mouse is followed within some 30 of its reports (15 to see that the
    old spacing is gone, 8 to know the new one): nothing made is held back for a beat the
    mouse no longer has."""
    h = Hold()
    last, nxt = beat_run(h, 8)
    start = nxt
    e = h.eps[0]
    for i in range(start, start + 70):      # now a report in every microframe
        h.host(uc.sof(i >> 3))
        h.idle(4)
        e.q = [mouse(0, 1, 0)]
        h.poll()
    for i in range(start + 70, start + 75):
        h.host(uc.sof(i >> 3))
        h.idle(4)
        h.poll()
    h.acc = 300
    made = []
    for i in range(start + 75, start + 85):
        h.host(uc.sof(i >> 3))
        h.idle(4)
        if h.poll()[0] == "data":
            made.append(i)
    assert made == [start + 75, start + 76, start + 77]


def test_keyboard_keys_and_report_ids():
    kb, ms = Ep(KBD, 5, 1), Ep(MOUSE, 5, 2)
    h = Hold(eps=[kb, ms], m_id=2, m_btn_off=1, k_id=0)
    kb.q = [bytes([0, 0, 4, 0, 0, 0, 0, 0])]
    h.poll(kb)
    assert h.poll(kb)[1] == kb.got[0]["pay"]
    h.u.set("key_add", 0x1A)
    h.u.set("k_want", 1)
    r = h.poll(kb)                                  # a copy of the last report, to be changed
    assert r[1] == bytes([0, 0, 4, 0, 0, 0, 0, 0]) and r[2]["go"] and r[2]["kind"] == KBD
    assert r[2]["len"] == 8 and r[2]["keys"] == (0x1A, 0)
    assert h.poll(kb) == ("nak",)
    h.u.set("key_add", 0)
    h.u.set("k_want", 0)
    r = h.poll(kb)                                  # the release
    assert r[2]["go"] and r[2]["keys"] == (0, 0)
    assert h.poll(kb) == ("nak",)
    # the mouse endpoint also carries reports with another ID: those are not changed,
    # and a made report is made from the last mouse report, not from one of them
    h.acc = 50
    ms.q = [bytes([2, 0b11, 9, 0, 9, 0, 0]), bytes([3, 0x55, 0x66])]
    h.poll(ms)
    r = h.poll(ms)
    assert r[1] == ms.q[0] if ms.q else True
    assert r[2]["go"] and r[2]["len"] == 7 and h.acc == 0
    h.acc = 20
    r = h.poll(ms)
    assert r[1] == bytes([3, 0x55, 0x66]) and not r[2]["go"] and h.acc == 20
    r = h.poll(ms)
    assert r[1] == bytes([2, 0b11, 0, 0, 0, 0, 0]) and r[2]["go"] and h.acc == 0
    assert h.marks == ["start", "ack"] * 2


def test_everything_arrives_once_whatever_is_lost(record):
    """Three endpoints polled at random; the devices send, stay silent, NAK with a report
    waiting; reports are damaged, ACKs are lost in both directions, the host misses
    packets.  Counts and buttons to add come and go all the time."""
    rng = random.Random(7)
    ms, kb, ot = Ep(MOUSE, 5, 1), Ep(KBD, 5, 2), Ep(KBD, 6, 1)
    h = Hold(eps=[ms, kb, ot])
    sent = {ms: [], kb: [], ot: []}
    added = 0
    seq = 0
    faults = dict(damage=0, our_ack_lost=0, missed=0, ack_lost=0, dev_nak=0)

    def new_report(e):
        nonlocal seq
        seq += 1
        if e is ms:
            r = mouse(rng.randrange(32), seq, -seq, rng.randrange(-3, 4))
        elif e is kb:
            r = bytes([rng.randrange(256), 0]) + struct.pack("<H", seq) + bytes(4)
        else:
            r = struct.pack("<H", seq) + bytes(rng.randrange(256) for _ in range(rng.randrange(0, 30)))
        e.q.append(r)
        sent[e].append(r)

    for step in range(1500):
        e = rng.choice((ms, ms, kb, ot))
        if rng.random() < 0.55:
            new_report(e)
        if rng.random() < 0.25:
            d = rng.randrange(-400, 400)
            h.acc += d
            added += d
        if rng.random() < 0.05:
            h.buttons(on=rng.randrange(32), off=rng.randrange(32))
        if rng.random() < 0.05:
            h.u.set("key_add", rng.randrange(1 << 16))
        kw = {}
        x = rng.random()
        if x < 0.06:
            kw["damage"] = True
        elif x < 0.12:
            kw["our_ack_lost"] = True
        elif x < 0.20 and e.q:
            kw["dev"] = "nak"
            faults["dev_nak"] += 1
        y = rng.random()
        if y < 0.07:
            kw["host"] = "missed"
        elif y < 0.14:
            kw["host"] = "ack_lost"
        for k in ("damage", "our_ack_lost"):
            faults[k] += k in kw
        if "host" in kw:
            faults[kw["host"]] += 1
        h.poll(e, **kw)

    # let everything run out
    for e in (ms, kb, ot):
        quiet = 0
        for _ in range(400):
            quiet = quiet + 1 if h.poll(e) == ("nak",) else 0
            if quiet == 2 and not e.q:
                break
        assert quiet == 2 and not e.q

    # the mouse's own reports all carry a number in X; the made ones have 0 there
    own = [g["pay"] for g in ms.got if struct.unpack("<Bhhb", g["pay"])[1] != 0]
    assert own == sent[ms]
    assert sum(g["take"] for g in ms.got) == added and h.acc == 0
    assert ms.got[-1]["btn"] == h.btn               # the host has the buttons as they are now
    # a made keyboard report is a copy of the one before it
    own = [p for i, p in enumerate(pays(kb)) if i == 0 or p != pays(kb)[i - 1]]
    assert own == sent[kb]
    assert kb.got[-1]["keys"] == (h.u.get("key_add"), 0)
    # an endpoint that is neither: every report once, never changed
    assert pays(ot) == sent[ot] and not any(g["go"] for g in ot.got)
    made = sum(c["made"] for c in h.commits)
    assert made > 50 and all(faults.values())
    record(polls=1500, reports=sum(len(v) for v in sent.values()), made_here=made,
           counts_added=added, **faults)


# ------------------------------------------------------------------------- behind a hub

def test_behind_a_hub():
    h = Hold()
    e = h.eps[0]
    sent = [mouse(i & 3, i, -i) for i in range(1, 8)]
    e.q = list(sent)
    h.ss(e)
    assert h.cs(e) == ("nak",)                      # stored; the host hears NAK
    assert not any(mine for _, mine in h.to_dev)    # the hub has ACKed the device already
    h.ss(e)
    r = h.cs(e)
    assert r[1] == sent[0] and r[3]
    r = h.cs(e, hub="nyet")                         # the host asks again: the same report
    assert r[1] == sent[0] and not r[3]
    h.ss(e)                                         # now it counts as taken
    r = h.cs(e, damage=True)                        # damaged by the hub: no answer at all,
    assert r == ("none",)                           #   the host asks again
    r = h.cs(e)
    assert r[1] == sent[1] and r[3]
    h.ss(e)
    # a report in two pieces
    assert h.cs(e, hub="mdata", pieces=4) == ("nyet",)
    r = h.cs(e, hub="rest", pieces=4)
    assert r[1] == sent[2] and r[3]
    # input to add: it goes into the mouse's reports and, when the hub says NAK, into
    # made ones; a take counts at the next start-split
    h.acc = 200
    h.ss(e)
    r = h.cs(e)
    assert r[1] == sent[3] and r[2]["go"] and h.acc == 200 and h.held
    h.ss(e)
    assert h.acc == 73
    r = h.cs(e, hub="nak")
    assert r[1] == sent[4] and r[2]["go"]
    r = h.cs(e, hub="nak")                          # asked again before the start-split
    assert r[1] == sent[4] and not r[3] and h.acc == 73
    h.ss(e)
    assert h.acc == 0
    h.acc = 30
    r = h.cs(e, hub="nak")                          # nothing waiting: a made report
    assert r[1] == mouse(sent[4][0], 0, 0) and r[2]["go"] and r[3]
    r = h.cs(e, hub="nyet")
    assert r[1] == mouse(sent[4][0], 0, 0) and not r[3] and h.acc == 30
    h.ss(e)
    assert h.acc == 0
    for _ in range(6):
        h.cs(e)
        h.ss(e)
    assert [p for p in pays(e) if p[1:] != bytes(5)] == sent
    assert sum(g["take"] for g in e.got) == 230
    assert [c["made"] for c in h.commits].count(1) == 1
    assert h.cs(e) == ("nak",)


# ------------------------------------------------------------------------- when the NAK goes out

def stored_with_nak(h, e, report):
    """The device sends `report` to an empty queue.  The host hears NAK; returns how many
    clocks after the start of the device's packet that NAK started."""
    assert not e.q
    e.q = [report]
    nh = len(h.to_host)
    assert h.poll(e) == ("nak",)
    assert h.acked and not e.q
    return h.to_host[nh]["t"] - h.t_dsop


def handed_over(h, e, report):
    r = h.poll(e)
    assert r[0] == "data" and r[1] == report and r[3], r


@pytest.mark.parametrize("every", [2, 4, 8, 16])
def test_no_extra_report_while_the_mouse_is_moving(every):
    """The mouse keeps reporting on its beat while movement is added between its reports.
    The added counts ride in the mouse's own reports: the host gets one report per beat,
    never one of the relay's own just in front of the mouse's."""
    h = Hold()
    e = h.eps[0]
    last, nxt = beat_run(h, every)
    start = -(-nxt // every) * every
    for i in range(nxt, start):
        h.host(uc.sof(i >> 3))
        h.idle(4)
        h.poll()
    n0, n, added, got = len(e.got), 30, 0, []
    for i in range(start, start + n * every + 2):
        h.host(uc.sof(i >> 3))
        h.idle(4)
        if i % every == 0 and i < start + n * every:
            e.q = [mouse(0, 1, 0)]
        if i % every == every // 2 and i < start + (n - 1) * every:
            h.acc += 5                      # a move arrives between two of the mouse's reports
            added += 5
        if h.poll()[0] == "data":
            got.append(i)
    assert [b - a for a, b in zip(got, got[1:])] == [every] * (n - 1), got
    assert all(i % every == 1 % every for i in got), got
    assert h.acc == 0 and sum(g["take"] for g in e.got[n0:]) == added
    assert not [c for c in h.commits[-n:] if c["made"]], "a report of the relay's own went out"


def test_a_button_pressed_before_a_resend_still_gets_its_report():
    """The host's ACK for a report is lost, a button is pressed, and the report goes out
    again unchanged (it must match its first copy).  The press has not been shown to the
    host by that, so a report is still made for it."""
    h = Hold()
    e = h.eps[0]
    e.q = [mouse(0b010, 3, 3)]
    h.poll()
    h.poll()
    e.q = [mouse(0b010, 1, 1)]
    assert h.poll() == ("nak",)
    r = h.poll(host="ack_lost")                     # handed over; its ACK does not get here
    assert r[0] == "data" and r[3] and not r[2]["go"]
    h.buttons(on=0b001)
    r = h.poll()                                    # the same report again, as it was
    assert r[0] == "data" and not r[3] and not r[2]["go"] and r[1] == mouse(0b010, 1, 1)
    r = h.poll()                                    # and now the press
    assert r[0] == "data" and r[2]["go"] and r[2]["btn"] == (1, 0), r
    assert h.poll() == ("nak",)


# ------------------------------------------------------------------------- the mouse's rhythm

def uf_run(h, first, upto, due, step=5, add=None):
    """Microframes first..upto-1, the mouse polled in each.  `due`: microframes in which the
    mouse has a report (of `step` counts).  `add`: {microframe: counts that arrive then}.
    Returns [(microframe, "own" or "made")] for every report the host took."""
    e = h.eps[0]
    out = []
    for i in range(first, upto):
        h.host(uc.sof(i >> 3))
        h.idle(4)
        if i in due:
            e.q = [mouse(0, step, 0)]
        if add and i in add:
            h.acc += add[i]
        r = h.poll()
        if r[0] == "data" and r[3]:
            out.append((i, "made" if r[1][1:3] == b"\x00\x00" else "own"))
    return out


def learn(h, gaps, n=80, step=5):
    """The mouse reports `n` times with these gaps in turn.  Returns the microframe after."""
    due, t = set(), 0
    for k in range(n):
        due.add(t)
        t += gaps[k % len(gaps)]
    uf_run(h, 0, t + 2, due, step)
    return t + 2


@pytest.mark.parametrize("gaps", [(6, 10), (7, 9, 8), (5, 11, 8, 8), (32,), (64,), (3,), (12,)])
def test_made_reports_follow_the_rhythm_of_the_mouse(gaps):
    """Whatever spacing the mouse's own reports have when it moves fast (an uneven wireless
    link, 250 or 125 Hz, a rate that is no power of two), reports made for a still mouse
    are spaced the same way, in the same order."""
    h = Hold()
    t = learn(h, gaps, n=90)
    quiet = t + 40 * max(gaps)
    uf_run(h, t, quiet, set())
    n = 12
    got = uf_run(h, quiet, quiet + (n + 2) * max(gaps), set(),
                 add={quiet + 1: 127 * n})
    made = [i for i, k in got if k == "made"]
    assert len(made) >= n - 1 and all(k == "made" for _, k in got)
    seen = [b - a for a, b in zip(made, made[1:])]
    assert set(seen) <= set(gaps), (seen, gaps)
    if len(set(gaps)) > 1:                          # and in the mouse's order
        two = {(gaps[k], gaps[(k + 1) % len(gaps)]) for k in range(len(gaps))}
        assert all(p in two for p in zip(seen, seen[1:])), (seen, gaps)


def test_nothing_is_made_between_the_reports_of_a_moving_mouse():
    """While the mouse is reporting, slowly and leaving reports out, what is to be added
    goes into its own reports.  A report is made only once it has been quiet for more
    than two of its report times."""
    h = Hold()
    t = learn(h, (8,))
    t = -(-t // 8) * 8
    # a slow hand: a report every 16 or 24 microframes, one count each
    due = set(range(t, t + 800, 40)) | set(range(t + 16, t + 800, 40))
    add = {i: 3 for i in range(t + 2, t + 780, 9)}
    got = uf_run(h, t, t + 800, due, step=1, add=add)
    assert [k for _, k in got].count("made") == 0, got[:12]
    assert h.acc <= 3 and sum(g["take"] for g in h.eps[0].got) >= sum(add.values()) - 3
    # reports 32 apart: the place 24 after each is open, the two before it are not
    t2 = t + 800
    due = set(range(t2, t2 + 640, 32))
    add = {i: 2 for i in range(t2 + 3, t2 + 620, 5)}
    got = uf_run(h, t2, t2 + 640, due, step=1, add=add)
    made = [i for i, k in got if k == "made"]
    own = [i for i, k in got if k == "own"]
    assert made and all((i - own[0]) % 8 == 0 for i in made), (made[:6], own[:3])
    assert all(min(i - o for o in own if o < i) == 24 for i in made), (made[:6], own[:6])


def test_slow_reports_and_pauses_do_not_change_the_rhythm():
    """Gaps of a mouse that moves slowly (it leaves reports out) and the gap after a
    pause are not its rhythm, and are not learned."""
    h = Hold()
    t = learn(h, (8,))
    t = -(-t // 8) * 8
    due = set(range(t, t + 1600, 24))                               # slow: one count each
    uf_run(h, t, t + 1600, due, step=1)
    t += 1600
    for k in range(20):                                             # stop, wait 5 ms, flick
        due = {t + 40, t + 48}
        uf_run(h, t, t + 80, due, step=9)
        t += 80
    quiet = t + 400
    uf_run(h, t, quiet, set())
    got = uf_run(h, quiet, quiet + 80, set(), add={quiet + 1: 127 * 8})
    made = [i for i, _ in got]
    assert len(made) >= 7 and {b - a for a, b in zip(made, made[1:])} == {8}, made


def test_made_reports_for_a_still_mouse_repeat_what_the_mouse_did():
    """A wireless mouse now and then reports a few polls late and the next one early to
    catch up.  The reports made for the still mouse have those pairs too, as often as the
    mouse had them and in the mouse's order: late, then early.  A single short gap while
    the hand slows down (a report that came late, with nothing fast about it) is not part
    of the rhythm and does not come back."""
    h = Hold()
    late = {100: (11, 5), 220: (10, 6), 350: (11, 5), 480: (10, 6)}
    due, t, learned = set(), 0, []
    k = 0
    while k < 600:
        due.add(t)
        if k in late:
            for gap in late[k]:
                t += gap
                learned.append(gap)
                due.add(t)
            due.discard(t)
            k += 2
        else:
            t += 8
            learned.append(8)
            k += 1
    uf_run(h, 0, t + 2, due)
    t += 2
    # slowing down to a stop: single counts, with a late and an early one among them
    slow, u = set(), -(-t // 8) * 8
    for gap in (16, 24, 15, 1, 16, 23, 1, 24, 16):
        slow.add(u)
        u += gap
    uf_run(h, t, u + 2, slow, step=1)
    quiet = u + 2 + 400
    uf_run(h, u + 2, quiet, set())
    n = 700
    got = uf_run(h, quiet, quiet + (n + 4) * 8, set(), add={quiet + 1: 127 * n})
    made = [i for i, _ in got]
    gaps = [b - a for a, b in zip(made, made[1:])]
    assert len(made) >= n - 1
    assert set(gaps) <= {8, 11, 5, 10, 6}, sorted(set(gaps))           # only gaps the mouse made
    assert min(gaps) >= 5
    for x, y in zip(gaps, gaps[1:]):                                    # late, then early
        assert (x != 11 or y == 5) and (x != 10 or y == 6), (x, y)
    off = lambda g: sum(1 for x in g if x != 8) / len(g)
    assert off(learned) / 1.5 <= off(gaps) <= off(learned) * 1.5, (off(learned), off(gaps))


def test_a_stretch_of_uneven_reports_comes_back_as_a_stretch():
    """A mouse whose clock sits on the edge of a poll for a while reports 3 and 5 polls
    apart in turn, a few hundred times, and then evenly again.  The reports made later
    have that stretch once, in one piece, not a pair of it every so often."""
    h = Hold()
    seq = [4] * 300 + [3, 5] * 100 + [4] * 300
    due, t = set(), 0
    for gap in seq:
        due.add(t)
        t += gap
    due.add(t)
    uf_run(h, 0, t + 2, due)
    quiet = t + 2 + 400
    uf_run(h, t + 2, quiet, set())
    n = 650                                         # less than once round what was learned
    got = uf_run(h, quiet, quiet + (n + 4) * 4, set(), add={quiet + 1: 127 * n})
    made = [i for i, _ in got]
    gaps = [b - a for a, b in zip(made, made[1:])]
    assert len(made) >= n - 1 and set(gaps) <= {3, 4, 5}, sorted(set(gaps))
    odd = [i for i, x in enumerate(gaps) if x != 4]
    assert len(odd) >= 60, len(odd)
    assert odd[-1] - odd[0] + 1 == len(odd), (odd[0], odd[-1], len(odd))   # one piece
    run = gaps[odd[0]:odd[-1] + 1]
    assert all(a != b for a, b in zip(run, run[1:])), run[:12]              # 3 and 5 in turn


@pytest.mark.parametrize("gap", [1, 2])
def test_a_mouse_that_reports_every_poll_or_every_other_is_learned_from_single_counts(gap):
    """At 8000 or 4000 reports a second a report seldom has 4 counts in it, however fast
    the hand.  Gaps of 1 or 2 polls count whatever the reports carry, once two come in a
    row."""
    h = Hold()
    t = learn(h, (gap,), n=90, step=1)
    quiet = t + 80
    uf_run(h, t, quiet, set())
    got = uf_run(h, quiet, quiet + 40, set(), add={quiet + 1: 127 * 12})
    made = [i for i, _ in got]
    assert len(made) >= 11 and {b - a for a, b in zip(made, made[1:])} == {gap}, made


def test_a_report_with_another_id_does_not_hold_made_reports_back():
    """A mouse whose endpoint also carries long reports with another report ID, for its
    own software.  One of those passing while reports are being made for the still mouse
    is not the mouse moving: the made reports go on, a report time apart.  (On a board
    they stopped for four report times after each, and the counts came in one lump.)"""
    h = Hold(m_id=1, m_btn_off=1, m_x_off=2, m_y_off=4)
    e = h.eps[0]

    def run(first, upto, due=(), add=None, other=()):
        out = []
        for i in range(first, upto):
            h.host(uc.sof(i >> 3))
            h.idle(4)
            if i in due:
                e.q = [bytes([1]) + mouse(0, 5, 0)]
            if i in other:
                e.q = [bytes([2]) + bytes((3 * j) & 0xFF for j in range(39))]
            if add and i in add:
                h.acc += add[i]
            r = h.poll()
            if r[0] == "data" and r[3]:
                out.append((i, "other" if r[1][0] == 2 else "made" if r[1][2:4] == b"\x00\x00" else "own"))
        return out

    run(0, 90 * 8 + 2, due=set(range(0, 90 * 8, 8)))
    quiet = 90 * 8 + 2 + 400
    run(90 * 8 + 2, quiet)
    got = run(quiet, quiet + 60 * 8, add={quiet + 1: 127 * 50}, other={quiet + 163, quiet + 331})
    assert [k for _, k in got].count("other") == 2 and "own" not in [k for _, k in got], got[:8]
    made = [i for i, k in got if k == "made"]
    gaps = [b - a for a, b in zip(made, made[1:])]
    assert len(made) >= 45 and max(gaps) <= 16 and gaps.count(16) <= 2, sorted(set(gaps))


def test_before_a_rhythm_is_known_a_report_is_made_at_any_poll():
    h = Hold()
    e = h.eps[0]
    e.q = [mouse(0, 1, 0)]
    h.poll()
    h.poll()
    got = uf_run(h, 0, 12, set(), add={3: 127 * 4})
    assert [i for i, _ in got] == [3, 4, 5, 6]


@pytest.mark.parametrize("old,new", [((8,), (32,)), ((2,), (16,)), ((8,), (6, 10)), ((16,), (4,))])
def test_the_rhythm_follows_a_mouse_set_to_another_rate(old, new):
    """Slower or faster, even or uneven: after some fast movement at the new setting the
    made reports are spaced as the mouse now is, with nothing left of the old spacing."""
    h = Hold()
    t = learn(h, old)
    t = -(-t // 64) * 64
    # Much slower or much faster, what was known is dropped after 15 reports.  A spacing
    # of about the same size takes the place of the old one as the memory turns: 2048.
    count = 2200 if max(new) < 2 * min(old) and 2 * min(new) > max(old) else 110
    due, u = set(), t
    for k in range(count):
        due.add(u)
        u += new[k % len(new)]
    uf_run(h, t, u + 2, due)
    quiet = u + 2 + 40 * max(new)
    uf_run(h, u + 2, quiet, set())
    got = uf_run(h, quiet, quiet + 12 * max(new), set(), add={quiet + 1: 127 * 10})
    made = [i for i, _ in got]
    assert len(made) >= 9 and {b - a for a, b in zip(made, made[1:])} <= set(new), (made, new)
