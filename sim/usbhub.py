"""Hubs.

HubFunction     a USB hub as a function: hub descriptor, port status and features, the
                status-change endpoint, port reset.
Node            one device in the tree: a function plus where it is plugged in.
HubTreeDevice   what sits on the relay's device port: the hub at the top of the tree,
                with every device behind it answering through it.
                  full-speed upstream   low-speed devices are reached with a PRE and
                                        answer at the low-speed bit rate
                  high-speed upstream   high-speed devices are repeated; everything
                                        slower goes through the transaction translator
                                        (start-split / complete-split)
                The hub and its devices are one model: the relay only ever sees the
                hub's upstream port, and that is modelled packet for packet, with the
                hub's own delay added for every tier a packet crosses.
HubDriver       the host's side: hub enumeration, port power / reset / status, address
                assignment, PRE and split transactions.
"""

import struct

import usbcodec as uc
from usbdev import UsbFunction, device_desc, config_desc
from usbdevice import UsbDevice
from usbhost import Target, HostError
from usbline import FS_BIT, LS_BIT, HS_BIT

US = 1_000_000
MS = 1_000_000_000

F_PORT_ENABLE, F_PORT_RESET, F_PORT_POWER = 1, 4, 8
F_C_PORT_CONNECTION, F_C_PORT_ENABLE, F_C_PORT_RESET = 16, 17, 20


class Port:
    __slots__ = ("node", "power", "enabled", "resetting", "c_conn", "c_reset", "c_enable", "gen")

    def __init__(self):
        self.node = None
        self.power = False
        self.enabled = False
        self.resetting = False
        self.c_conn = False
        self.c_reset = False
        self.c_enable = False
        self.gen = 0


class HubFunction(UsbFunction):
    def __init__(self, name, nports=7, hs_capable=True, t_port_reset=2 * MS):
        dd = device_desc(bcd_usb=0x0200, mps0=64, pid=0x0100 + nports, dev_class=9)
        iface = struct.pack("<BBBBBBBBB", 9, 4, 0, 0, 1, 9, 0, 0, 0)
        ep = struct.pack("<BBBBHB", 7, 5, 0x81, 3, (nports + 8) // 8, 12)
        cd = config_desc([iface + ep], attrs=0xE0, max_power=0)
        q = struct.pack("<BBHBBBBBB", 10, 6, 0x0200, 9, 0, 0, 64, 1, 0) if hs_capable else None
        UsbFunction.__init__(self, name, dd, cd, ("Sim", "Sim Hub"), {}, qualifier=q)
        self.nports = nports
        self.ports = [None] + [Port() for _ in range(nports)]
        self.t_port_reset = t_port_reset
        self.node = None
        self.tree = None
        self.in_toggle[1] = 0
        self.port_resets = 0
        nbytes = (nports + 8) // 8
        self.hub_desc = bytes([7 + 2 * nbytes, 0x29, nports, 0x09, 0x00, 1, 0]) + \
            bytes(nbytes) + b"\xff" * nbytes

    def bus_reset(self, count=True):
        UsbFunction.bus_reset(self, count)
        for p in getattr(self, "ports", [None])[1:]:
            p.power = p.enabled = p.resetting = False
            p.c_conn = p.c_reset = p.c_enable = False
            p.gen += 1

    # ---- requests ------------------------------------------------------------------
    def get_data(self, bm, req, val, idx, length):
        if bm == 0xA0 and req == 6 and val >> 8 == 0x29:
            return self.hub_desc
        if bm == 0xA0 and req == 0:
            return bytes(4)
        if bm == 0xA3 and req == 0 and 1 <= idx <= self.nports:
            p = self.ports[idx]
            n = p.node
            st = (1 if n is not None else 0) | (2 if p.enabled else 0) | (0x10 if p.resetting else 0) \
                | (0x100 if p.power else 0)
            if n is not None and n.native == "ls":
                st |= 0x200
            if n is not None and p.enabled and n.op_speed == "hs":
                st |= 0x400
            ch = (1 if p.c_conn else 0) | (2 if p.c_enable else 0) | (0x10 if p.c_reset else 0)
            return struct.pack("<HH", st, ch)
        return UsbFunction.get_data(self, bm, req, val, idx, length)

    def set_request(self, bm, req, val, idx, length):
        if bm == 0x23 and req in (1, 3) and 1 <= (idx & 0xFF) <= self.nports:
            p = self.ports[idx & 0xFF]
            on = req == 3
            if val == F_PORT_POWER:
                p.power = on
                if on and p.node is not None:
                    p.c_conn = True
                if not on:
                    p.enabled = False
            elif val == F_PORT_RESET and on:
                self._start_reset(idx & 0xFF)
            elif val == F_PORT_ENABLE and not on:
                p.enabled = False
            elif val == F_C_PORT_CONNECTION and not on:
                p.c_conn = False
            elif val == F_C_PORT_RESET and not on:
                p.c_reset = False
            elif val == F_C_PORT_ENABLE and not on:
                p.c_enable = False
            return True
        if bm == 0x20 and req in (1, 3):
            return True
        return UsbFunction.set_request(self, bm, req, val, idx, length)

    def _start_reset(self, i):
        p = self.ports[i]
        if p.node is None or not p.power:
            return
        p.resetting = True
        p.enabled = False
        p.gen += 1
        self.port_resets += 1
        self.tree.sim.at(self.tree.sim.now + self.t_port_reset, self._reset_done, i, p.gen)

    def _reset_done(self, i, gen):
        p = self.ports[i]
        if gen != p.gen or p.node is None:
            return
        n = p.node
        p.resetting = False
        p.enabled = True
        p.c_reset = True
        n.op_speed = "hs" if (self.node.op_speed == "hs" and n.hs_capable) else n.native
        n.func.bus_reset()

    # ---- status-change endpoint ------------------------------------------------------
    def _bitmap(self):
        v = 0
        for i in range(1, self.nports + 1):
            p = self.ports[i]
            if p.c_conn or p.c_reset or p.c_enable:
                v |= 1 << i
        return v

    def in_token(self, ep):
        if ep != 1:
            return UsbFunction.in_token(self, ep)
        if not self.configured:
            return None
        v = self._bitmap()
        if not v:
            self.stats["nak"] += 1
            return "nak"
        n = (self.nports + 8) // 8
        return ("data", uc.DATA1 if self.in_toggle[1] else uc.DATA0, v.to_bytes(n, "little"))

    def in_acked(self, ep):
        if ep != 1:
            return UsbFunction.in_acked(self, ep)
        self.stats["ack"] += 1
        self.in_toggle[1] ^= 1


class Node:
    def __init__(self, func, native="fs", hs_capable=False):
        self.func = func
        self.native = native            # 'ls' or 'fs': how the device attaches
        self.hs_capable = hs_capable and native == "fs"
        self.op_speed = native          # speed of its upstream link right now
        self.parent = None
        self.port = 0
        self.is_hub = isinstance(func, HubFunction)
        if self.is_hub:
            func.node = self

    def children(self):
        return [p.node for p in self.func.ports[1:] if p.node is not None] if self.is_hub else []

    def all_below(self):
        out = []
        for c in self.children():
            out.append(c)
            out.extend(c.all_below())
        return out


class HubTreeDevice(UsbDevice):
    def __init__(self, sim, bus, end, root, rng=None, hub_delay_fs_ps=40_000,
                 hub_delay_hs_bits=40, ls_resp_bits=2.0, **kw):
        UsbDevice.__init__(self, sim, bus, end, root.func, False, rng,
                           hs_capable=root.hs_capable, **kw)
        self.root = root
        self.hub_delay_fs_ps = hub_delay_fs_ps
        self.hub_delay_hs_bits = hub_delay_hs_bits
        self.ls_resp_bits = ls_resp_bits
        self.tt = {}
        self.mdata_every = 0            # every nth interrupt report comes back in two pieces
        self._n_int = 0
        self.splits_seen = dict(start=0, complete=0, nyet=0, mdata=0)
        self.pre_seen = 0
        self.port.alt_bit = LS_BIT
        self._bind(root)

    def _bind(self, node):
        if node.is_hub:
            node.func.tree = self
            for c in node.children():
                self._bind(c)

    # ---- topology --------------------------------------------------------------------
    def plug(self, *a):
        """plug()                  the whole tree into the relay
           plug(hub_node, port, node)   a device into a hub port"""
        if not a:
            self.root.op_speed = "fs"
            return UsbDevice.plug(self)
        hub, i, node = a
        p = hub.func.ports[i]
        assert p.node is None
        p.node = node
        node.parent = hub
        node.port = i
        node.op_speed = node.native
        node.func.bus_reset()
        self._bind(node)
        if p.power:
            p.c_conn = True

    def unplug(self, *a):
        if not a:
            return UsbDevice.unplug(self)
        hub, i = a
        p = hub.func.ports[i]
        node = p.node
        p.node = None
        p.enabled = False
        p.resetting = False
        p.gen += 1
        p.c_conn = True
        if node is not None:
            node.parent = None
        return node

    def _fs_mode(self):
        UsbDevice._fs_mode(self)
        self.root.op_speed = "fs"

    def _hs_mode(self):
        UsbDevice._hs_mode(self)
        self.root.op_speed = "hs"

    def reachable(self, n):
        while n.parent is not None:
            p = n.parent.func.ports[n.port]
            if not (p.enabled and p.node is n):
                return False
            n = n.parent
        return n is self.root

    def nodes(self):
        return [self.root] + self.root.all_below()

    def find(self, addr):
        hit = None
        stack = [self.root]
        while stack:
            n = stack.pop()
            if n.func.addr == addr:
                assert hit is None, f"two devices answer to address {addr}"
                hit = n
            if n.is_hub:
                for p in n.func.ports[1:]:
                    if p.node is not None and p.enabled:
                        stack.append(p.node)
        return hit

    @staticmethod
    def depth(n):
        """Hubs between this device and the relay."""
        d = 0
        while n.parent is not None:
            d += 1
            n = n.parent
        return d

    @staticmethod
    def tt_of(n):
        """(hub node, port) of the transaction translator serving this device."""
        while n.parent is not None:
            if n.parent.op_speed == "hs" and n.op_speed != "hs":
                return n.parent, n.port
            n = n.parent
        return None

    # ---- traffic ---------------------------------------------------------------------
    def _handle(self, gen, link, rx):
        if rx.error or rx.pkt is None:
            self.bad_packets += 1
            return
        p = rx.pkt
        hs = link is self.hsport
        if hs and p.pid == uc.SPLIT:
            yield from self._split(gen, link, rx)
            return
        if p.pid not in (uc.SETUP, uc.OUT, uc.IN, uc.PING):
            return
        node = self.find(p.addr)
        if node is None:
            return
        d = self.depth(node)
        if hs:
            if node.op_speed != "hs":
                return                      # only reachable through a split
            lag = 2 * d * self.hub_delay_hs_bits * HS_BIT
            yield from self._xact(gen, link, rx, node.func, True,
                                  int(self.hs_resp_bits * HS_BIT) + lag,
                                  self.hs_timeout_bits * HS_BIT - lag, HS_BIT)
            return
        ls = node.op_speed == "ls"
        if ls != bool(rx.pre):
            return                          # wrong signalling for this device: it does not see it
        lag = 2 * d * self.hub_delay_fs_ps
        if ls:
            self.pre_seen += 1
            yield from self._xact(gen, link, rx, node.func, False,
                                  int(self.ls_resp_bits * LS_BIT) + lag,
                                  self.timeout_bits * LS_BIT - lag + 22 * FS_BIT, LS_BIT,
                                  send_kw=dict(bit_ps=LS_BIT), pre=True)
        else:
            yield from self._xact(gen, link, rx, node.func, False,
                                  int(self.resp_bits * self.bit) + lag,
                                  self.timeout_bits * self.bit - lag, self.bit)

    def _split(self, gen, link, rx):
        """Transaction translator of a high-speed hub."""
        sim = self.sim
        sp = rx.pkt
        ev, trx = yield ((link.packet,), 400 * HS_BIT)
        if ev is None or trx.error or trx.pkt is None or trx.pkt.pid not in (uc.SETUP, uc.OUT, uc.IN):
            self.bad_packets += 1
            return
        tok = trx.pkt
        hubn = self.find(sp.addr)
        if hubn is None or not hubn.is_hub or hubn.op_speed != "hs":
            return
        resp = int(self.hs_resp_bits * HS_BIT) + 2 * self.depth(hubn) * self.hub_delay_hs_bits * HS_BIT
        key = (id(hubn), sp.port, tok.addr, tok.ep, tok.pid)

        def reply(t_ref, raw):
            t = t_ref + resp
            if t > sim.now:
                yield t - sim.now
            if self._alive(gen):
                yield from link.send(raw)

        if sp.sc == 0:
            # start-split: the translator runs the transaction with the device now
            node = self.find(tok.addr)
            if node is None or self.tt_of(node) != (hubn, sp.port):
                return
            if sp.s != (1 if node.op_speed == "ls" else 0):
                return
            func = node.func
            slow = LS_BIT if node.op_speed == "ls" else FS_BIT
            self.splits_seen["start"] += 1
            if tok.pid == uc.IN:
                res = func.in_token(tok.ep)
                n = 0
                if isinstance(res, tuple):
                    func.stats["data"] += 1
                    func.in_acked(tok.ep)       # the translator acknowledges on the slow side
                    n = len(res[2])
                    if sp.et == 3 and self.mdata_every and n >= 2:
                        # a report that crosses a microframe boundary on the slow side:
                        # the first piece comes back as MDATA, the rest as DATA0/1
                        self._n_int += 1
                        if self._n_int % self.mdata_every == 0:
                            res = ("pieces", res[1], res[2], n // 2)
                self.tt[key] = (res, sim.now + (70 + 10 * n) * slow)
                if sp.et != 3:
                    yield from reply(trx.t_end, uc.handshake(uc.ACK))
                return
            ev, drx = yield ((link.packet,), 12_000 * HS_BIT)
            if ev is None or drx.error or drx.pkt is None or drx.pkt.pid not in (uc.DATA0, uc.DATA1):
                self.bad_packets += 1
                return
            if tok.pid == uc.SETUP:
                func.handle_setup(drx.pkt.payload)
                res = "ack"
            else:
                res = func.out_data(tok.ep, drx.pkt.pid, drx.pkt.payload, False)
            self.tt[key] = (res, sim.now + (70 + 10 * len(drx.pkt.payload)) * slow)
            yield from reply(drx.t_end, uc.handshake(uc.ACK))
            return

        self.splits_seen["complete"] += 1
        st = self.tt.get(key)
        if st is None or sim.now < st[1]:
            self.splits_seen["nyet"] += 1
            yield from reply(trx.t_end, uc.handshake(uc.NYET))
            return
        # the result stays until the next start-split: a host that did not get the
        # answer asks again and is told the same
        res = st[0]
        if isinstance(res, tuple) and res[0] == "pieces":
            self.splits_seen["mdata"] += 1
            raw = uc.data(uc.MDATA, res[2][:res[3]])
            self.tt[key] = (("data", res[1], res[2][res[3]:]), st[1])
        elif isinstance(res, tuple):
            raw = uc.data(res[1], res[2])
        elif res is None:
            raw = uc.handshake(uc.ERR)          # the device did not answer the translator
        else:
            raw = uc.handshake({"ack": uc.ACK, "nak": uc.NAK, "stall": uc.STALL, "nyet": uc.ACK}[res])
        yield from reply(trx.t_end, raw)


# ---- host side -------------------------------------------------------------------------

class HubDriver:
    def __init__(self, host, addr_recovery=200 * US, cs_gap=125 * US, tolerant=False):
        self.host = host
        host.hubs = self
        self.addr_recovery = addr_recovery
        self.cs_gap = cs_gap
        self.tolerant = tolerant    # a device that will not enumerate: switch its port off, carry on
        self.failed = []            # such devices: dict(hub, port, speed, why)
        self._claimed = None
        self.free = list(range(1, 128))
        self.devs = {}              # address -> record
        self.stats = dict(ssplit=0, csplit=0, nyet=0, pre=0, port_resets=0, removed=0, missed=0)
        self.miss_data = 0              # the host does not get the nth report from now: it asks again
        self._n_data = 0

    # ---- low speed behind a full-speed hub: PRE --------------------------------------
    def _ls_send(self, raw):
        port = self.host.port
        yield from port.send(uc.handshake(uc.PRE), eop=False)
        yield 4 * FS_BIT                    # hub set-up time
        self.stats["pre"] += 1
        return (yield from port.send(raw, bit_ps=LS_BIT))

    def _ls_gap(self, t_ref):
        t = t_ref + 2 * LS_BIT
        if t > self.host.sim.now:
            yield t - self.host.sim.now

    def _pre_setup(self, dev, setup):
        h = self.host
        for _ in range(3):
            yield from h._before(8 * 160)
            h._check()
            h.xacts += 1
            t = yield from self._ls_send(uc.token(uc.SETUP, dev.addr, 0))
            yield from self._ls_gap(t)
            t = yield from self._ls_send(uc.data(uc.DATA0, setup))
            rx = yield from h._response(t, "SETUP/LS", bit=LS_BIT)
            if rx is not None and rx.pkt.pid == uc.ACK:
                yield from self._ls_gap(rx.t_end)
                return "ack"
            yield 20 * LS_BIT
        return "timeout"

    def _pre_in(self, dev, ep):
        h = self.host
        yield from h._before(8 * 200)
        h._check()
        h.xacts += 1
        t = yield from self._ls_send(uc.token(uc.IN, dev.addr, ep))
        rx = yield from h._response(t, "IN/LS", bit=LS_BIT)
        if rx is None:
            yield 20 * LS_BIT
            return "timeout"
        p = rx.pkt
        yield from self._ls_gap(rx.t_end)
        if p.pid in (uc.DATA0, uc.DATA1):
            t = yield from self._ls_send(uc.handshake(uc.ACK))
            yield from self._ls_gap(t)
            return ("data", p.pid, p.payload)
        if p.pid == uc.NAK:
            h.naks += 1
            return "nak"
        if p.pid == uc.STALL:
            h.stalls += 1
            return "stall"
        return "timeout"

    def _pre_out(self, dev, ep, pid, payload):
        h = self.host
        yield from h._before(8 * (140 + 10 * len(payload)))
        h._check()
        h.xacts += 1
        t = yield from self._ls_send(uc.token(uc.OUT, dev.addr, ep))
        yield from self._ls_gap(t)
        t = yield from self._ls_send(uc.data(pid, payload))
        rx = yield from h._response(t, "OUT/LS", bit=LS_BIT)
        if rx is None:
            yield 20 * LS_BIT
            return "timeout"
        yield from self._ls_gap(rx.t_end)
        if rx.pkt.pid == uc.NAK:
            h.naks += 1
        return {uc.ACK: "ack", uc.NAK: "nak", uc.STALL: "stall"}.get(rx.pkt.pid, "timeout")

    # ---- full / low speed behind a high-speed hub: split transactions ------------------
    def _pair(self, dev, sc, et, token, data=None, expect=True):
        """SPLIT + token (+ data), then the hub's answer."""
        h = self.host
        yield from h._before(500 + (10 * len(data) if data else 0))
        h._check()
        h.xacts += 1
        self.stats["csplit" if sc else "ssplit"] += 1
        s = 1 if dev.speed == "ls" else 0
        t = yield from h._send(uc.split(dev.hub, sc, dev.port, s, 0, et))
        yield from h._gap(t)
        t = yield from h._send(token)
        if data is not None:
            yield from h._gap(t)
            t = yield from h._send(data)
        if not expect:
            yield from h._gap(t)
            return None
        rx = yield from h._response(t, "CSPLIT" if sc else "SSPLIT")
        if rx is not None:
            yield from h._gap(rx.t_end, True)
        return rx

    def _start(self, dev, et, token, data=None):
        """Start-split until the translator accepts it.  -> True / False"""
        errs = 0
        for _ in range(200):
            rx = yield from self._pair(dev, 0, et, token, data)
            if rx is None:
                errs += 1
                if errs >= 3:
                    return False
            elif rx.pkt.pid == uc.ACK:
                return True
            yield from self.host.idle(self.cs_gap)
        return False

    def _complete(self, dev, et, token):
        """Complete-split until there is a result.  -> packet or None"""
        errs = 0
        for _ in range(400):
            yield from self.host.idle(self.cs_gap)
            rx = yield from self._pair(dev, 1, et, token)
            if rx is None:
                errs += 1
                if errs >= 3:
                    return None
                continue
            if rx.pkt.pid == uc.NYET:
                self.stats["nyet"] += 1
                continue
            if et == 3 and rx.pkt.pid in (uc.DATA0, uc.DATA1) and self.miss_data:
                self._n_data += 1
                if self._n_data == self.miss_data:
                    self.miss_data = self._n_data = 0
                    self.stats["missed"] += 1
                    errs += 1
                    continue
            return rx.pkt
        return None

    def _split_setup(self, dev, setup):
        tok = uc.token(uc.SETUP, dev.addr, 0)
        if not (yield from self._start(dev, 0, tok, uc.data(uc.DATA0, setup))):
            return "timeout"
        p = yield from self._complete(dev, 0, tok)
        return "ack" if p is not None and p.pid == uc.ACK else "timeout"

    def _split_in(self, dev, ep):
        h = self.host
        et = 0 if ep == 0 else 3
        tok = uc.token(uc.IN, dev.addr, ep)
        if et == 3:
            yield from self._pair(dev, 0, 3, tok, expect=False)     # no handshake to an interrupt start-split
        elif not (yield from self._start(dev, 0, tok)):
            return "timeout"
        p = yield from self._complete(dev, et, tok)
        head = b""
        while p is not None and p.pid == uc.MDATA:          # more of it in the next microframe
            head += p.payload
            p = yield from self._complete(dev, et, tok)
        if p is None or p.pid == uc.ERR:
            return "timeout"
        if p.pid in (uc.DATA0, uc.DATA1):
            return ("data", p.pid, head + p.payload)
        if p.pid == uc.NAK:
            h.naks += 1
            return "nak"
        if p.pid == uc.STALL:
            h.stalls += 1
            return "stall"
        return "timeout"

    def _split_out(self, dev, ep, pid, payload):
        h = self.host
        tok = uc.token(uc.OUT, dev.addr, ep)
        if not (yield from self._start(dev, 0, tok, uc.data(pid, payload))):
            return "timeout"
        p = yield from self._complete(dev, 0, tok)
        if p is None:
            return "timeout"
        if p.pid == uc.NAK:
            h.naks += 1
        return {uc.ACK: "ack", uc.NAK: "nak", uc.STALL: "stall"}.get(p.pid, "timeout")

    # ---- dispatch (called by Host for every route that is not direct) ------------------
    def xact_setup(self, dev, setup):
        f = self._pre_setup if dev.route == "pre" else self._split_setup
        return (yield from f(dev, setup))

    def xact_in(self, dev, ep):
        f = self._pre_in if dev.route == "pre" else self._split_in
        return (yield from f(dev, ep))

    def xact_out(self, dev, ep, pid, payload):
        f = self._pre_out if dev.route == "pre" else self._split_out
        return (yield from f(dev, ep, pid, payload))

    # ---- enumeration -----------------------------------------------------------------
    def _need(self, res, what):
        st, d = res
        if st != "ok":
            raise HostError(f"{what}: {st}")
        return d

    def _enum(self, dev0):
        """Short enumeration of the device answering at address 0 through `dev0`."""
        h = self.host
        d8 = self._need((yield from h.get_descriptor(dev0, 1, 0, 8, 8)), "device descriptor (8)")
        dev0.mps0 = d8[7]
        addr = self.free.pop(0)
        self._claimed = addr
        self._need((yield from h.control(dev0, 0x00, 5, addr, 0, 0)), "SET_ADDRESS")
        yield from h.idle(self.addr_recovery)
        dev = Target(addr, d8[7], dev0.route, dev0.speed, dev0.hub, dev0.port)
        dd = self._need((yield from h.get_descriptor(dev, 1, 0, 18)), "device descriptor")
        c9 = self._need((yield from h.get_descriptor(dev, 2, 0, 9)), "config descriptor (9)")
        cfg = self._need((yield from h.get_descriptor(dev, 2, 0, c9[2] | (c9[3] << 8))), "config descriptor")
        self._need((yield from h.control(dev, 0x00, 9, 1, 0, 0)), "SET_CONFIGURATION")
        for k in [k for k in h.in_toggles if k[0] == addr]:
            del h.in_toggles[k]             # a new device at this address starts at DATA0
        self._claimed = None
        eps = []
        i = 0
        while i < len(cfg):
            if cfg[i + 1] == 5 and cfg[i + 2] & 0x80:
                eps.append(cfg[i + 2] & 0xF)
            i += cfg[i]
        return dict(addr=addr, target=dev, device=dd, config=cfg, in_eps=eps,
                    is_hub=dd[4] == 9, parent=None, port=0, link=dev0.speed, tt=None, nports=0)

    def _hub_init(self, rec):
        h = self.host
        t = rec["target"]
        hd = self._need((yield from h.control(t, 0xA0, 6, 0x2900, 0, 16)), "hub descriptor")
        rec["nports"] = hd[2]
        for p in range(1, hd[2] + 1):
            self._need((yield from h.control(t, 0x23, 3, F_PORT_POWER, p, 0)), "port power")

    def start(self):
        """Generator: enumerate the device on the root port (already reset)."""
        h = self.host
        rec = yield from self._enum(Target(0, 8, "direct", h.speed))
        self.devs[rec["addr"]] = rec
        if rec["is_hub"]:
            yield from self._hub_init(rec)
        return rec

    def _port_status(self, hubrec, port):
        d = self._need((yield from self.host.control(hubrec["target"], 0xA3, 0, 0, port, 4)), "port status")
        return struct.unpack("<HH", d)

    def _feature(self, hubrec, port, feat, on):
        self._need((yield from self.host.control(hubrec["target"], 0x23, 3 if on else 1, feat, port, 0)),
                   "port feature")

    def _route(self, hubrec, port, speed):
        root = self.host.speed
        if root == "hs":
            if hubrec["link"] == "hs":
                if speed == "hs":
                    return Target(0, 8, "direct", "hs"), None
                tt = (hubrec["addr"], port)
            else:
                tt = hubrec["tt"]
            return Target(0, 8, "split", speed, tt[0], tt[1]), tt
        if speed == "ls":
            return Target(0, 8, "pre", "ls"), None
        return Target(0, 8, "direct", "fs"), None

    def _attach(self, hubrec, port):
        h = self.host
        yield from self._feature(hubrec, port, F_PORT_RESET, True)
        self.stats["port_resets"] += 1
        for _ in range(100):
            yield from h.idle(1 * MS)
            st, ch = yield from self._port_status(hubrec, port)
            if ch & 0x10:
                break
        else:
            raise HostError("port reset never completed")
        yield from self._feature(hubrec, port, F_C_PORT_RESET, False)
        if not st & 1:
            return None
        speed = "ls" if st & 0x200 else ("hs" if st & 0x400 else "fs")
        dev0, tt = self._route(hubrec, port, speed)
        self._claimed = None
        try:
            rec = yield from self._enum(dev0)
        except HostError as e:
            if not self.tolerant:
                raise
            # what a host does with a device that will not enumerate: take the address
            # back and disable the port, so the rest of the bus is not disturbed
            if self._claimed is not None:
                self.free.append(self._claimed)
                self.free.sort()
                self._claimed = None
            self.failed.append(dict(hub=hubrec["addr"], port=port, speed=speed, why=str(e)))
            yield from self._feature(hubrec, port, F_PORT_ENABLE, False)
            return None
        rec.update(parent=hubrec["addr"], port=port, link=speed, tt=tt)
        self.devs[rec["addr"]] = rec
        if rec["is_hub"]:
            yield from self._hub_init(rec)
        return rec

    def _detach(self, hub_addr, port):
        gone = [a for a, r in self.devs.items() if r["parent"] == hub_addr and r["port"] == port]
        for a in gone:
            r = self.devs.pop(a)
            self.stats["removed"] += 1
            if r["is_hub"]:
                for p in range(1, r["nports"] + 1):
                    self._detach(a, p)
            self.free.append(a)
            self.free.sort()

    def service(self, hubrec):
        """Generator: read one hub's status-change endpoint and deal with every port it
        reports.  Returns the number of ports handled."""
        h = self.host
        t = hubrec["target"]
        r = yield from h.xact_in(t, 1)
        if not isinstance(r, tuple):
            return 0
        bits = int.from_bytes(r[2], "little")
        n = 0
        for port in range(1, hubrec["nports"] + 1):
            if not bits & (1 << port):
                continue
            n += 1
            st, ch = yield from self._port_status(hubrec, port)
            if ch & 1:
                yield from self._feature(hubrec, port, F_C_PORT_CONNECTION, False)
                self._detach(hubrec["addr"], port)
                if st & 1:
                    yield from self._attach(hubrec, port)
            if ch & 0x10:
                yield from self._feature(hubrec, port, F_C_PORT_RESET, False)
            if ch & 2:
                yield from self._feature(hubrec, port, F_C_PORT_ENABLE, False)
        return n

    def settle(self, quiet_rounds=2, gap=500 * US, max_rounds=2000):
        """Generator: keep servicing every hub until nothing changes any more."""
        quiet = 0
        for _ in range(max_rounds):
            n = 0
            for rec in [r for r in list(self.devs.values()) if r["is_hub"]]:
                if rec["addr"] in self.devs:
                    n += yield from self.service(rec)
            quiet = 0 if n else quiet + 1
            if quiet >= quiet_rounds:
                return
            yield from self.host.idle(gap)
        raise HostError("hub tree never settled")
