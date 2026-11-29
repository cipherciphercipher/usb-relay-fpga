"""A UsbFunction on a wire pair: the transport side of a simulated device.

Full and low speed are bit-level (LinePort): own bit clock, programmable response delay,
the 16 bit-time time-out while waiting for the host's ACK.

A high-speed-capable device attaches as full speed, answers a bus reset with a chirp K
and, if the hub side chirps K-J-K-J-K-J back, switches to high speed (packet-level,
HsPort).  At high speed it treats 3 ms of silence as reset-or-suspend, as USB 2.0
7.1.7.6 describes.
"""

import usbcodec as uc
from kernel import Event
from usbline import LinePort, HsPort, FS_BIT, LS_BIT, HS_BIT, SE0, K_FS

US = 1_000_000
MS = 1_000_000_000


class UsbDevice:
    def __init__(self, sim, bus, end, func, low_speed=False, rng=None, ppm=0,
                 resp_bits=2.0, timeout_bits=16, skew_ps=0, jitter_ps=0,
                 hs_capable=False, hs_resp_bits=16, hs_timeout_bits=736, hs_ppm=0,
                 t_chirp_start=300 * US, t_chirp=2 * MS, t_wtfs=2 * MS, chirp_limit=None):
        self.sim = sim
        self.bus = bus
        self.end = end
        self.func = func
        self.ls = low_speed
        self.rng = rng
        nominal = LS_BIT if low_speed else FS_BIT
        self.bit = int(round(nominal * (1 + ppm * 1e-6)))
        self.resp_bits = resp_bits
        self.timeout_bits = timeout_bits
        self.hs_capable = hs_capable and not low_speed
        self.hs_resp_bits = hs_resp_bits
        self.hs_timeout_bits = hs_timeout_bits
        self.t_chirp_start = t_chirp_start
        self.t_chirp = t_chirp
        self.t_wtfs = t_wtfs
        self.chirp_limit = chirp_limit      # misbehaving device: only chirps this many times
        self.port = LinePort(sim, bus, end, low_speed, nominal, rng, skew_ps, jitter_ps)
        self.port.tx_bit = self.bit
        self.port.mute = True
        self.hsport = HsPort(sim, bus, end)
        self.hsport.tx_bit = int(round(HS_BIT * (1 + hs_ppm * 1e-6)))
        self.speed = "ls" if low_speed else "fs"
        self.plugged = False
        self._gen = 0
        self.handshake_waits = []       # bit times from our EOP to the host's ACK
        self.missed_acks = 0
        self.bad_packets = 0
        self.chirps = 0
        self.hs_entries = 0
        self.suspends = 0
        self.resumes = 0
        self.resets_seen = 0

    # ---- plug / unplug ---------------------------------------------------------------
    def plug(self):
        self.plugged = True
        self._gen += 1
        self._fs_mode()
        self.func.bus_reset()
        self.sim.spawn(self._run(self._gen), self.func.name)

    def unplug(self):
        self.plugged = False
        self._gen += 1
        self.port.mute = True
        self.port.release()
        self.port.mute = True
        self.hsport.active = False
        self.bus.set_hs_chirp(self.end, None)
        self.bus.set_hs_term(self.end, False)
        self.bus.set_pull(self.end)

    def _fs_mode(self):
        self.speed = "ls" if self.ls else "fs"
        self.hsport.active = False
        self.bus.set_hs_term(self.end, False)
        if self.ls:
            self.bus.set_pull(self.end, pu_dm=1)
        else:
            self.bus.set_pull(self.end, pu_dp=1)
        self.port.mute = False
        self.port._lvl = "J"
        self.port._in_pkt = False
        self.port._se0_since = None

    def _hs_mode(self):
        self.speed = "hs"
        self.port.mute = True
        self.bus.set_pull(self.end)
        self.bus.set_hs_term(self.end, True)
        self.hsport.active = True
        self.hs_entries += 1

    def _alive(self, gen):
        return gen == self._gen and self.plugged

    # ---- main loop -----------------------------------------------------------------
    def _run(self, gen):
        port, hsport, func = self.port, self.hsport, self.func
        while self._alive(gen):
            if self.speed == "hs":
                ev, val = yield ((hsport.packet,), 3 * MS)
                if not self._alive(gen):
                    return
                if ev is None:
                    # the hub side keeps chirping until the end of a reset: not idle
                    log = self.bus.hs_chirp_log
                    chirping = self.bus.hs_level is not None or (
                        log and self.sim.now - log[-1][0] < 3 * MS)
                    if not chirping:
                        yield from self._hs_idle(gen)
                else:
                    yield from self._handle(gen, hsport, val)
                continue
            ev, val = yield ((port.packet, port.long_se0, port.se0_end), 50 * MS)
            if not self._alive(gen):
                return
            if ev is port.long_se0:
                yield from self._on_reset(gen, self.t_chirp_start)
            elif ev is port.se0_end:
                func.bus_reset()
            elif ev is port.packet:
                yield from self._handle(gen, port, val)

    # ---- reset, chirp, suspend -------------------------------------------------------
    def _on_reset(self, gen, chirp_delay):
        self.resets_seen += 1
        self.func.bus_reset()
        if self.hs_capable and (self.chirp_limit is None or self.chirps < self.chirp_limit):
            if (yield from self._negotiate(gen, chirp_delay)):
                self.func.bus_reset(False)
                return
        bus = self.bus
        while self._alive(gen) and bus.state == SE0:
            yield ((bus.changed,), 100 * MS)
        self.func.bus_reset(False)
        self.port._se0_since = None
        self.port._lvl = "J"

    def _negotiate(self, gen, chirp_delay):
        """High-speed detection handshake, device side.  Returns True at high speed."""
        sim, bus, end = self.sim, self.bus, self.end
        other = 1 - end
        if chirp_delay:
            yield chirp_delay
        if not self._alive(gen) or bus.state != SE0:
            return False
        self.chirps += 1
        bus.set_hs_chirp(end, "K")
        yield self.t_chirp
        bus.set_hs_chirp(end, None)
        if not self._alive(gen):
            return False
        deadline = sim.now + self.t_wtfs
        n = 0
        expect = "K"
        while n < 6 and sim.now < deadline and self._alive(gen):
            if bus.hs_chirp[other] != expect:
                yield ((bus.hs_changed,), deadline - sim.now)
                continue
            t0 = sim.now
            while bus.hs_chirp[other] == expect and sim.now - t0 < 2_500_000:
                yield ((bus.hs_changed,), 2_500_000 - (sim.now - t0))
            if sim.now - t0 >= 2_500_000:           # held for t_FILT: counts
                n += 1
                expect = "J" if expect == "K" else "K"
        if n >= 6 and self._alive(gen):
            self._hs_mode()
            return True
        return False

    def _hs_idle(self, gen):
        """3 ms without a packet at high speed: reset or suspend?"""
        bus, end, sim = self.bus, self.end, self.sim
        self.hsport.active = False
        bus.set_hs_term(end, False)
        bus.set_pull(end, pu_dp=1)
        yield 500 * US
        if not self._alive(gen):
            return
        if bus.state == SE0:
            self.speed = "fs"
            yield from self._on_reset(gen, 0)
            if self.speed != "hs":
                self._fs_mode()
            return
        self.suspends += 1
        while self._alive(gen):
            yield ((bus.changed,), 100 * MS)
            if bus.state == K_FS:
                while self._alive(gen) and bus.state == K_FS:
                    yield ((bus.changed,), 100 * MS)
                if bus.state == SE0:                # resume ends in high-speed idle
                    self.resumes += 1
                    self._hs_mode()
                    self.hs_entries -= 1
                    return
            elif bus.state == SE0:
                ev, _ = yield ((bus.changed,), 2_500_000)
                if ev is None:
                    self.speed = "fs"
                    yield from self._on_reset(gen, self.t_chirp_start)
                    if self.speed != "hs":
                        self._fs_mode()
                    return

    # ---- transactions --------------------------------------------------------------
    def _handle(self, gen, link, rx):
        """A packet arrived.  If it is a token for our function, run the transaction."""
        if rx.error or rx.pkt is None:
            self.bad_packets += 1
            return
        p = rx.pkt
        if p.pid not in (uc.SETUP, uc.OUT, uc.IN, uc.PING) or p.addr != self.func.addr:
            return
        hs = link is self.hsport
        bit = HS_BIT if hs else self.bit
        yield from self._xact(gen, link, rx, self.func, hs,
                              int((self.hs_resp_bits if hs else self.resp_bits) * bit),
                              (self.hs_timeout_bits if hs else self.timeout_bits) * bit, bit)

    def _xact(self, gen, link, rx, func, hs, resp_ps, tmo_ps, bit, send_kw=None, pre=False):
        """One transaction between the host and `func`, starting from the token `rx`.

        resp_ps   delay from the end of the host's packet to the start of our answer
        tmo_ps    how long we wait for the host's handshake after our data
        send_kw   extra arguments for link.send (low speed through a full-speed hub)
        pre       host packets for this device arrive behind a PRE
        """
        sim = self.sim
        p = rx.pkt
        kw = send_kw or {}

        def reply(t_ref, raw):
            t = t_ref + resp_ps
            if t > sim.now:
                yield t - sim.now
            if not self._alive(gen):
                return None
            return (yield from link.send(raw, **kw))

        if p.pid == uc.PING:
            res = func.ping(p.ep)
            if res is not None:
                yield from reply(rx.t_end, uc.handshake(
                    {"ack": uc.ACK, "nak": uc.NAK, "stall": uc.STALL}[res]))
            return
        if p.pid == uc.IN:
            res = func.in_token(p.ep)
            if res is None:
                return
            if res == "nak":
                yield from reply(rx.t_end, uc.handshake(uc.NAK))
            elif res == "stall":
                yield from reply(rx.t_end, uc.handshake(uc.STALL))
            else:
                _, pid, payload = res
                func.stats["data"] += 1
                t_eop = yield from reply(rx.t_end, uc.data(pid, payload))
                if t_eop is None:
                    return
                ev2, _ = yield ((link.sop,), t_eop + tmo_ps - sim.now)
                if ev2 is None:
                    self.missed_acks += 1
                    func.in_not_acked(p.ep)
                    return
                self.handshake_waits.append((sim.now - t_eop) / bit)
                ev3, hs_pkt = yield ((link.packet,), 400 * bit)
                if (ev3 is not None and hs_pkt.pkt is not None and hs_pkt.pkt.ok
                        and hs_pkt.pkt.pid == uc.ACK and bool(hs_pkt.pre) == pre):
                    func.in_acked(p.ep)
                else:
                    func.in_not_acked(p.ep)
            return
        # SETUP / OUT: the data packet follows (it may be 1024 bytes long)
        ev2, drx = yield ((link.packet,), 12_000 * bit)
        if (ev2 is None or drx.error or drx.pkt is None or bool(drx.pre) != pre
                or drx.pkt.pid not in (uc.DATA0, uc.DATA1)):
            self.bad_packets += 1
            return
        if p.pid == uc.SETUP:
            if p.ep != 0 or len(drx.pkt.payload) != 8:
                return
            func.handle_setup(drx.pkt.payload)
            res = "ack"
        else:
            res = func.out_data(p.ep, drx.pkt.pid, drx.pkt.payload, hs)
        if res is None:
            return
        pid = {"ack": uc.ACK, "nak": uc.NAK, "stall": uc.STALL, "nyet": uc.NYET}[res]
        yield from reply(drx.t_end, uc.handshake(pid))
