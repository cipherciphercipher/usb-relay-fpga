"""Simulated USB host (root port) for low, full and high speed.

Behaves like a real host controller as far as the relay can tell:
  * connect debounce, bus reset, reset recovery
  * high-speed detection during reset: waits for the device's chirp K and answers with
    K-J-K-J... until shortly before the end of the reset
  * SOF every millisecond (full speed), a keep-alive EOP (low speed), or a micro-SOF
    every 125 us (high speed)
  * SETUP / IN / OUT / PING transactions with the real bus turn-around time-out
    (USB 2.0 section 7.1.19): if no response has started `timeout_bits` after the end of
    the host's packet the transaction has failed.  The specification lets a host wait
    16 to 18 bit times at full/low speed and 736 to 816 at high speed; the defaults
    here are 16 and 736, the least patient host the specification permits.
  * retries on NAK, three strikes on time-out
"""

import struct

import usbcodec as uc
from kernel import Event
from usbline import LinePort, HsPort, FS_BIT, LS_BIT, HS_BIT, SE0

US = 1_000_000
MS = 1_000_000_000


class HostError(Exception):
    pass


class Disconnected(Exception):
    pass


class Target:
    """One device as the host addresses it: address, endpoint-0 packet size and how to
    reach it (see usbhub.py for devices behind hubs)."""

    def __init__(self, addr=0, mps0=8, route="direct", speed=None, hub=None, port=0):
        self.addr = addr
        self.mps0 = mps0
        self.route = route          # 'direct', 'pre' (low speed behind a full-speed hub),
        self.speed = speed          # 'split' (full/low speed behind a high-speed hub)
        self.hub = hub
        self.port = port
        self.toggles = {}


class Host:
    def __init__(self, sim, bus, end=0, rng=None, ppm=0, timeout_bits=16, ipd_bits=2.0,
                 t_debounce=100 * MS, t_reset=20 * MS, t_recovery=10 * MS,
                 frame_ps=1 * MS, skew_ps=0, jitter_ps=0, nak_retry_bits=20,
                 hs_capable=False, hs_timeout_bits=736, hs_ipd_bits=88, hs_rsp_bits=32,
                 t_chirp=50 * US, t_chirp_gap=50 * US):
        self.sim = sim
        self.bus = bus
        self.end = end
        self.rng = rng
        self.ppm = ppm
        self.timeout_bits = timeout_bits
        self.ipd_bits = ipd_bits
        self.t_debounce = t_debounce
        self.t_reset = t_reset
        self.t_recovery = t_recovery
        self.frame_ps = frame_ps
        self.skew_ps = skew_ps
        self.jitter_ps = jitter_ps
        self.nak_retry_bits = nak_retry_bits
        self.hs_capable = hs_capable
        self.hs_timeout_bits = hs_timeout_bits
        self.hs_ipd_bits = hs_ipd_bits
        self.hs_rsp_bits = hs_rsp_bits
        self.t_chirp = t_chirp
        self.t_chirp_gap = t_chirp_gap
        self.port = None
        self.fsport = None
        self.hsport = HsPort(sim, bus, end)
        self.hsport.tx_bit = int(round(HS_BIT * (1 + ppm * 1e-6)))
        self.speed = None           # speed the link runs at now: 'ls', 'fs', 'hs'
        self.conn_speed = None      # speed the device attached with
        self.frame = 0
        self.uframe = 0
        self.next_sof = None
        self.gone = False
        self.turnarounds = []       # (bit times, what) from end of host packet to response SOP
        self.timeouts = 0
        self.crc_errors = 0
        self.naks = 0
        self.stalls = 0
        self.nyets = 0
        self.xacts = 0
        self.sofs = 0
        self.log = []
        self.chirp_k_seen = []      # duration of each device chirp K, ps
        self.in_toggles = {}        # (address, endpoint) -> expected data PID
        self.framing = True
        bus.set_pull(end, pd_dp=1, pd_dm=1)

    # ---- port ------------------------------------------------------------------
    def wait_connect(self):
        """Generator: returns 'fs' or 'ls' once the line has been steady for t_debounce."""
        bus = self.bus
        while True:
            st = bus.state
            if st in ((1, 0), (0, 1)):
                ev, _ = yield ((bus.changed,), self.t_debounce)
                if ev is None:
                    return "fs" if st == (1, 0) else "ls"
            else:
                yield bus.changed

    def wait_disconnect(self, timeout):
        """Generator: True if the line goes to SE0 for 2.5 us within `timeout`."""
        bus = self.bus
        end = self.sim.now + timeout
        while self.sim.now < end:
            if bus.state == SE0:
                ev, _ = yield ((bus.changed,), 2_500_000)
                if ev is None:
                    return True
            else:
                ev, _ = yield ((bus.changed,), end - self.sim.now)
        return False

    def open_port(self, speed):
        """Set the link up for 'ls' / 'fs' (as the device attached)."""
        self.conn_speed = speed
        self._use(speed)

    def _use(self, speed):
        self.speed = speed
        if self.fsport is not None:
            self.fsport.detach()
            self.fsport = None
        self.hsport.active = False
        if speed == "hs":
            self.port = self.hsport
            self.hsport.active = True
            self.bit = HS_BIT
            self._tmo = self.hs_timeout_bits
            self._ipd = self.hs_ipd_bits
            self._rsp = self.hs_rsp_bits
            self._frame = 125 * US
        else:
            ls = speed == "ls"
            nominal = LS_BIT if ls else FS_BIT
            self.bit = nominal
            self.fsport = LinePort(self.sim, self.bus, self.end, ls, nominal, self.rng,
                                   self.skew_ps, self.jitter_ps)
            self.fsport.tx_bit = int(round(nominal * (1 + self.ppm * 1e-6)))
            self.fsport.alt_bit = None if ls else LS_BIT
            self.fsport.long_se0._waiters.append(self._on_long_se0)
            self.port = self.fsport
            self._tmo = self.timeout_bits
            self._ipd = self.ipd_bits
            self._rsp = self.ipd_bits
            self._frame = self.frame_ps
        self.gone = False

    def _on_long_se0(self, ev, t0):
        # SE0 that we are not driving ourselves: the device has gone
        if self.fsport is not None and ev is self.fsport.long_se0:
            if not self.fsport.mute:
                self.gone = True
            self.fsport.long_se0._waiters.append(self._on_long_se0)

    def reset(self, duration=None):
        """Generator: drive a bus reset (with the high-speed handshake if this host is
        high-speed capable), then start framing.  Returns the speed the link ends up at."""
        sim, bus, end = self.sim, self.bus, self.end
        other = 1 - end
        dur = duration or self.t_reset
        if self.fsport is not None:
            self.fsport.mute = True
        self.hsport.active = False
        self.next_sof = None
        t0 = sim.now
        bus.drive(end, SE0)
        hs = False
        if self.hs_capable and self.conn_speed == "fs":
            bus.set_hs_term(end, True)
            t_lim = t0 + min(dur - 600 * US, 7500 * US)
            seen = False
            while sim.now < t_lim:
                if bus.hs_chirp[other] == "K":
                    t_k = sim.now
                    while bus.hs_chirp[other] == "K" and sim.now - t_k < 2_500_000:
                        yield ((bus.hs_changed,), 2_500_000 - (sim.now - t_k))
                    if sim.now - t_k >= 2_500_000:
                        seen = True
                        break
                else:
                    yield ((bus.hs_changed,), t_lim - sim.now)
            if seen:
                while bus.hs_chirp[other] == "K" and sim.now < t0 + dur - 500 * US:
                    yield ((bus.hs_changed,), t0 + dur - 500 * US - sim.now)
                self.chirp_k_seen.append(sim.now - t_k)
                yield self.t_chirp_gap
                t_stop = max(t0 + dur - 300 * US, sim.now + 8 * self.t_chirp)
                lvl = "K"
                while sim.now < t_stop:
                    bus.set_hs_chirp(end, lvl)
                    yield self.t_chirp
                    lvl = "J" if lvl == "K" else "K"
                bus.set_hs_chirp(end, None)
                hs = True
        if sim.now < t0 + dur:
            yield t0 + dur - sim.now
        bus.drive(end, None)
        if hs:
            self._use("hs")
            yield 100 * US
        else:
            bus.set_hs_term(end, False)
            self._use(self.conn_speed)
            self.fsport.mute = True
            # the device's pull-up brings the line back to J
            yield 2 * US
            self.fsport.mute = False
            self.fsport._lvl = "J"
            self.fsport._se0_since = None
        self.gone = False
        self.uframe = 0
        self.in_toggles.clear()
        self.next_sof = sim.now + 100_000
        yield from self.idle(self.t_recovery)
        return self.speed

    # ---- framing ---------------------------------------------------------------
    def _wait_sof(self):
        sim, port = self.sim, self.port
        if self.next_sof > sim.now:
            yield self.next_sof - sim.now
        self._check()
        self.sofs += 1
        if self.speed == "ls":
            port.mute = True
            self.bus.drive(self.end, SE0)
            yield 2 * port.tx_bit
            self.bus.drive(self.end, port.J)
            yield port.tx_bit
            port.release()
            self.frame = (self.frame + 1) & 0x7FF
        elif self.speed == "hs":
            yield from port.send(uc.sof(self.frame), eop_bits=40)
            if not self.bus.hs_term[1 - self.end]:
                self.gone = True            # disconnect envelope detector
            self.uframe = (self.uframe + 1) & 7
            if self.uframe == 0:
                self.frame = (self.frame + 1) & 0x7FF
        else:
            yield from port.send(uc.sof(self.frame))
            self.frame = (self.frame + 1) & 0x7FF
        self.next_sof += self._frame
        yield int(self._ipd * self.bit)

    def _before(self, need_bits):
        if self.framing and self.sim.now + (need_bits + 30) * self.bit >= self.next_sof:
            yield from self._wait_sof()

    def idle(self, ps):
        end = self.sim.now + ps
        while self.sim.now < end:
            if self.framing and self.next_sof is not None and self.next_sof <= end:
                yield from self._wait_sof()
            else:
                yield end - self.sim.now
        self._check()

    def _check(self):
        if self.gone:
            raise Disconnected()

    # ---- packets ---------------------------------------------------------------
    def _send(self, raw):
        t_eop = yield from self.port.send(raw)
        return t_eop

    def _gap(self, t_ref, after_rx=False):
        t = t_ref + int((self._rsp if after_rx else self._ipd) * self.bit)
        if t > self.sim.now:
            yield t - self.sim.now

    def _response(self, t_eop, what, bit=None, tmo=None):
        """Wait for the response to the packet that ended at t_eop."""
        port = self.port
        bit = bit or self.bit
        left = t_eop + (tmo or self._tmo) * bit - self.sim.now
        ev, _ = yield ((port.sop,), left)
        if ev is None:
            self.timeouts += 1
            self.log.append((self.sim.now, "TIMEOUT", what))
            return None
        self.turnarounds.append(((self.sim.now - t_eop) / bit, what))
        ev, rx = yield ((port.packet,), 12_000 * bit)
        if ev is None:
            self.log.append((self.sim.now, "NO-EOP", what))
            return None
        if rx.error or rx.pkt is None:
            self.crc_errors += 1
            self.log.append((self.sim.now, "BAD", what, rx.error))
            return None
        return rx

    @staticmethod
    def _t(dev):
        return dev if isinstance(dev, Target) else Target(dev)

    def xact_setup(self, dev, setup):
        """Generator -> 'ack' or 'timeout'."""
        dev = self._t(dev)
        if dev.route != "direct":
            return (yield from self.hubs.xact_setup(dev, setup))
        for _ in range(3):
            yield from self._before(120)
            self._check()
            self.xacts += 1
            t = yield from self._send(uc.token(uc.SETUP, dev.addr, 0))
            yield from self._gap(t)
            t = yield from self._send(uc.data(uc.DATA0, setup))
            rx = yield from self._response(t, "SETUP")
            if rx is not None and rx.pkt.pid == uc.ACK:
                yield from self._gap(rx.t_end, True)
                return "ack"
            yield 20 * self.bit
        return "timeout"

    def xact_in(self, dev, ep, payload_bits=90):
        """Generator -> ('data', pid, payload) | 'nak' | 'stall' | 'timeout'."""
        dev = self._t(dev)
        if dev.route != "direct":
            return (yield from self.hubs.xact_in(dev, ep))
        yield from self._before(60 + payload_bits)
        self._check()
        self.xacts += 1
        t = yield from self._send(uc.token(uc.IN, dev.addr, ep))
        rx = yield from self._response(t, "IN")
        if rx is None:
            yield 20 * self.bit
            return "timeout"
        p = rx.pkt
        if p.pid in (uc.DATA0, uc.DATA1):
            yield from self._gap(rx.t_end, True)
            t = yield from self._send(uc.handshake(uc.ACK))
            yield from self._gap(t)
            return ("data", p.pid, p.payload)
        yield from self._gap(rx.t_end, True)
        if p.pid == uc.NAK:
            self.naks += 1
            return "nak"
        if p.pid == uc.STALL:
            self.stalls += 1
            return "stall"
        return "timeout"

    def xact_out(self, dev, ep, pid, payload):
        """Generator -> 'ack' | 'nak' | 'stall' | 'nyet' | 'timeout'."""
        dev = self._t(dev)
        if dev.route != "direct":
            return (yield from self.hubs.xact_out(dev, ep, pid, payload))
        yield from self._before(80 + 10 * len(payload))
        self._check()
        self.xacts += 1
        t = yield from self._send(uc.token(uc.OUT, dev.addr, ep))
        yield from self._gap(t)
        t = yield from self._send(uc.data(pid, payload))
        rx = yield from self._response(t, "OUT")
        if rx is None:
            yield 20 * self.bit
            return "timeout"
        yield from self._gap(rx.t_end, True)
        if rx.pkt.pid == uc.NAK:
            self.naks += 1
        if rx.pkt.pid == uc.STALL:
            self.stalls += 1
        if rx.pkt.pid == uc.NYET:
            self.nyets += 1
        return {uc.ACK: "ack", uc.NAK: "nak", uc.STALL: "stall", uc.NYET: "nyet"}.get(rx.pkt.pid, "timeout")

    def xact_ping(self, dev, ep):
        """Generator (high speed) -> 'ack' | 'nak' | 'stall' | 'timeout'."""
        dev = self._t(dev)
        yield from self._before(80)
        self._check()
        self.xacts += 1
        t = yield from self._send(uc.token(uc.PING, dev.addr, ep))
        rx = yield from self._response(t, "PING")
        if rx is None:
            return "timeout"
        yield from self._gap(rx.t_end, True)
        return {uc.ACK: "ack", uc.NAK: "nak", uc.STALL: "stall"}.get(rx.pkt.pid, "timeout")

    # ---- transfers -------------------------------------------------------------
    def control(self, dev, bm, req, val, idx, length, data=b"", mps=None, max_naks=400):
        """Generator -> (status, data).  status: 'ok', 'stall', 'timeout'."""
        dev = self._t(dev)
        mps = mps or dev.mps0
        setup = struct.pack("<BBHHH", bm, req, val, idx, length)
        if (yield from self.xact_setup(dev, setup)) != "ack":
            return "timeout", b""
        buf = b""
        errs = 0
        naks = 0

        def backoff():
            yield self.nak_retry_bits * self.bit

        if bm & 0x80:
            toggle = uc.DATA1
            while len(buf) < length:
                r = yield from self.xact_in(dev, 0, 12 * mps + 40)
                if r == "nak":
                    naks += 1
                    if naks > max_naks:
                        return "timeout", buf
                    yield from backoff()
                    continue
                if r == "stall":
                    return "stall", buf
                if r == "timeout":
                    errs += 1
                    if errs >= 3:
                        return "timeout", buf
                    continue
                _, pid, payload = r
                if pid != toggle:
                    continue                    # retransmission: already have it
                toggle = uc.DATA0 if toggle == uc.DATA1 else uc.DATA1
                buf += payload
                if len(payload) < mps:
                    break
            while True:                         # status stage
                r = yield from self.xact_out(dev, 0, uc.DATA1, b"")
                if r in ("ack", "nyet"):
                    return "ok", buf
                if r == "stall":
                    return "stall", buf
                if r == "nak":
                    naks += 1
                    if naks > max_naks:
                        return "timeout", buf
                    yield from backoff()
                    continue
                errs += 1
                if errs >= 3:
                    return "timeout", buf
        else:
            toggle = uc.DATA1
            off = 0
            ping = False
            while off < len(data):
                if ping:                        # after a NYET: ask before sending more
                    r = yield from self.xact_ping(dev, 0)
                    if r == "nak":
                        yield from backoff()
                        continue
                    if r != "ack":
                        return "timeout", b""
                    ping = False
                chunk = data[off:off + mps]
                r = yield from self.xact_out(dev, 0, toggle, chunk)
                if r in ("ack", "nyet"):
                    off += len(chunk)
                    toggle = uc.DATA0 if toggle == uc.DATA1 else uc.DATA1
                    ping = r == "nyet"
                elif r == "stall":
                    return "stall", b""
                elif r == "nak":
                    yield from backoff()
                else:
                    errs += 1
                    if errs >= 3:
                        return "timeout", b""
            while True:
                r = yield from self.xact_in(dev, 0, 40)
                if r == "nak":
                    naks += 1
                    if naks > max_naks:
                        return "timeout", b""
                    yield from backoff()
                    continue
                if r == "stall":
                    return "stall", b""
                if r == "timeout":
                    errs += 1
                    if errs >= 3:
                        return "timeout", b""
                    continue
                return "ok", b""

    def get_descriptor(self, dev, dtype, index, length, mps=None, recipient=0x80, widx=0):
        return (yield from self.control(dev, recipient, 6, (dtype << 8) | index, widx, length, mps=mps))

    def enumerate(self, addr=1, second_reset=True, dev0=None, reset=None):
        """Generator: enumerate one device the way a PC does.  Returns a dict with
        everything the host read, for comparison with what the device holds.

        dev0 is the Target for the device while it still has address 0 (default: the
        device on the root port); `reset` is the generator function that resets it."""
        out = {}
        dev0 = dev0 or Target(0)
        reset = reset or self.reset

        def need(res, what):
            st, d = res
            if st != "ok":
                raise HostError(f"{what}: {st}")
            return d

        d8 = need((yield from self.get_descriptor(dev0, 1, 0, 8, 8)), "device descriptor (8)")
        mps = d8[7]
        out["mps0"] = mps
        if second_reset:
            yield from reset()
        dev0.mps0 = mps
        need((yield from self.control(dev0, 0x00, 5, addr, 0, 0)), "SET_ADDRESS")
        yield from self.idle(2 * MS)
        dev = Target(addr, mps, dev0.route, dev0.speed, dev0.hub, dev0.port)
        out["target"] = dev
        out["device"] = need((yield from self.get_descriptor(dev, 1, 0, 18)), "device descriptor")
        st, q = yield from self.get_descriptor(dev, 6, 0, 10)
        out["qualifier"] = (st, q)
        c9 = need((yield from self.get_descriptor(dev, 2, 0, 9)), "config descriptor (9)")
        total = c9[2] | (c9[3] << 8)
        out["config"] = need((yield from self.get_descriptor(dev, 2, 0, total)), "config descriptor")
        out["strings"] = []
        for i in range(3):
            out["strings"].append(need((yield from self.get_descriptor(dev, 3, i, 255)), f"string {i}"))
        need((yield from self.control(dev, 0x00, 9, 1, 0, 0)), "SET_CONFIGURATION")
        for k in [k for k in self.in_toggles if k[0] == addr]:
            del self.in_toggles[k]
        out["hid"] = {}
        cfg = out["config"]
        i = 0
        iface = None
        out["in_eps"] = []
        while i < len(cfg):
            ln, t = cfg[i], cfg[i + 1]
            if t == 4:
                iface = cfg[i + 2]
            elif t == 0x21:
                rlen = cfg[i + 7] | (cfg[i + 8] << 8)
                out["hid"][iface] = rlen
            elif t == 5 and cfg[i + 2] & 0x80:
                out["in_eps"].append((cfg[i + 2] & 0xF, cfg[i + 4] | (cfg[i + 5] << 8), cfg[i + 6]))
            i += ln
        out["reports"] = {}
        for iface, rlen in out["hid"].items():
            need((yield from self.control(dev, 0x21, 0x0A, 0, iface, 0)), "SET_IDLE")
            out["reports"][iface] = need(
                (yield from self.get_descriptor(dev, 0x22, 0, rlen, recipient=0x81, widx=iface)),
                "HID report descriptor")
        return out

    def poll(self, dev, ep, count, interval_ps, max_polls=100000):
        """Generator: poll an interrupt IN endpoint until `count` reports have arrived.
        Returns the list of reports, in order."""
        dev = self._t(dev)
        got = []
        toggle = self.in_toggles.get((dev.addr, ep), uc.DATA0)
        polls = 0
        errs = 0
        while len(got) < count and polls < max_polls:
            polls += 1
            r = yield from self.xact_in(dev, ep)
            if isinstance(r, tuple):
                errs = 0
                if r[1] == toggle:
                    got.append(r[2])
                    toggle = uc.DATA1 if toggle == uc.DATA0 else uc.DATA0
            elif r == "timeout":
                errs += 1
                if errs >= 3:
                    raise HostError("interrupt IN: three time-outs in a row")
            elif r == "stall":
                raise HostError("interrupt IN stalled")
            else:
                errs = 0
            if interval_ps:
                yield from self.idle(interval_ps)
        self.in_toggles[(dev.addr, ep)] = toggle
        self.polls = polls
        return got
