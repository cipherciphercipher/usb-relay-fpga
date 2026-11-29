"""The USB wire pair between two transceivers, and a bit-level full/low-speed
transceiver (LinePort) used by the simulated host, mouse and hub.

Bus
    Two ends (0 and 1).  Each end may drive the pair, and has pull-up / pull-down
    resistors.  The bus resolves that to a (D+, D-) state, keeps a log of every change,
    notes any time two ends fight each other, and tells its listeners.

    Passive changes (a pull-up charging a released line, pull-downs discharging it) take
    time; driven changes are immediate.

    High-speed signalling is carried separately (see hs_* members): chirps as a level,
    packets as timed byte strings.  The full-speed single-ended receivers do not see it.
"""

from kernel import Event
import usbcodec as uc

FS_BIT = 83_333         # ps
LS_BIT = 666_667        # ps
HS_BIT = 2_083          # ps (480 Mb/s)

J_FS, K_FS = (1, 0), (0, 1)
J_LS, K_LS = (0, 1), (1, 0)
SE0 = (0, 0)


class Bus:
    def __init__(self, sim, name, rise_ps=100_000, fall_ps=400_000):
        self.sim = sim
        self.name = name
        self.rise_ps = rise_ps
        self.fall_ps = fall_ps
        self.drv = [None, None]                     # (dp, dm) or None
        self.pull = [(0, 0, 0, 0), (0, 0, 0, 0)]    # (pu_dp, pu_dm, pd_dp, pd_dm)
        self.dp = 0
        self.dm = 0
        self.log = [(0, 0, 0)]
        self.listeners = []                         # fn(dp, dm)
        self.changed = Event()
        self.contention = []                        # (t_start, t_end, drive0, drive1)
        self._fight = None
        self._gen = 0
        # high speed
        self.hs_term = [False, False]               # 45 ohm terminations enabled
        self.hs_chirp = [None, None]                # None / 'K' / 'J'
        self.hs_level = None
        self.hs_listeners = []                      # fn(kind, end, payload)
        self.hs_log = []                            # (t_start, t_end, end, bytes, error)
        self.hs_busy_until = [0, 0]
        self.hs_collisions = []
        self.hs_changed = Event()
        self.hs_chirp_log = []                      # (t, end, level)

    # ---- full / low speed --------------------------------------------------------
    def drive(self, end, val):
        if self.drv[end] != val:
            self.drv[end] = val
            self._resolve()

    def set_pull(self, end, pu_dp=0, pu_dm=0, pd_dp=0, pd_dm=0):
        p = (int(bool(pu_dp)), int(bool(pu_dm)), int(bool(pd_dp)), int(bool(pd_dm)))
        if self.pull[end] != p:
            self.pull[end] = p
            self._resolve()

    @property
    def state(self):
        return (self.dp, self.dm)

    def _resolve(self):
        self._gen += 1
        now = self.sim.now
        a, b = self.drv
        if a is not None and b is not None and a != b:
            if self._fight is None:
                self._fight = (now, a, b)
            return
        if self._fight is not None:
            t0, fa, fb = self._fight
            self._fight = None
            if now > t0:
                self.contention.append((t0, now, fa, fb))
        d = a if a is not None else b
        if d is not None:
            self._set(d[0], d[1])
            return
        if self.hs_term[0] or self.hs_term[1]:
            # 45 ohm to ground on both lines swamps any pull-up: the line reads SE0
            self._set(0, 0)
            return
        p, q = self.pull
        tdp = 1 if (p[0] or q[0]) else (0 if (p[2] or q[2]) else self.dp)
        tdm = 1 if (p[1] or q[1]) else (0 if (p[3] or q[3]) else self.dm)
        if (tdp, tdm) != (self.dp, self.dm):
            rising = tdp > self.dp or tdm > self.dm
            self.sim.at(now + (self.rise_ps if rising else self.fall_ps),
                        self._passive, self._gen, tdp, tdm)

    def _passive(self, gen, dp, dm):
        if gen == self._gen:
            self._set(dp, dm)

    def _set(self, dp, dm):
        if dp != self.dp or dm != self.dm:
            self.dp = dp
            self.dm = dm
            self.log.append((self.sim.now, dp, dm))
            for fn in self.listeners:
                fn(dp, dm)
            self.changed.fire((dp, dm))

    def finish(self):
        """Close an open contention interval at the end of a run."""
        if self._fight is not None:
            t0, fa, fb = self._fight
            self._fight = None
            self.contention.append((t0, self.sim.now, fa, fb))

    # ---- high speed --------------------------------------------------------------
    # Listeners get (kind, end, payload):
    #   "term"    payload = on/off
    #   "chirp"   payload = level now on the wire (None / 'K' / 'J')
    #   "sop"     payload = t_start            a packet starts leaving `end`
    #   "packet"  payload = (raw, t_start, duration_ps, error, bit_ps)   its full contents
    # A model that knows the whole packet up front announces both at once (hs_send).  A
    # PHY that is fed bytes as it goes announces "sop" first and "packet" once the link
    # has finished the packet, which is still before the packet has ended on the wire.
    def set_hs_term(self, end, on):
        on = bool(on)
        if self.hs_term[end] != on:
            self.hs_term[end] = on
            self._resolve()
            for fn in self.hs_listeners:
                fn("term", end, on)
            self.hs_changed.fire(None)

    def set_hs_chirp(self, end, level):
        if self.hs_chirp[end] != level:
            self.hs_chirp[end] = level
            a, b = self.hs_chirp
            lvl = a if a is not None else b
            if a is not None and b is not None and a != b:
                self.hs_collisions.append((self.sim.now, "chirp", a, b))
            if lvl != self.hs_level:
                self.hs_level = lvl
                self.hs_chirp_log.append((self.sim.now, end, lvl))
                for fn in self.hs_listeners:
                    fn("chirp", end, lvl)
                self.hs_changed.fire(None)

    def hs_tx_begin(self, end, t_start):
        if t_start < self.hs_busy_until[1 - end]:
            self.hs_collisions.append((t_start, "packet", end, None))
        self.hs_busy_until[end] = t_start + 48 * HS_BIT
        for fn in self.hs_listeners:
            fn("sop", end, t_start)

    def hs_tx_finish(self, end, raw, t_start, eop_bits=8, error=False, bit_ps=HS_BIT):
        nbits = 32 + uc.stuffed_bit_count(raw) + eop_bits
        dur = nbits * bit_ps
        self.hs_busy_until[end] = t_start + dur
        self.hs_log.append((t_start, t_start + dur, end, bytes(raw), error))
        for fn in self.hs_listeners:
            fn("packet", end, (bytes(raw), t_start, dur, error, bit_ps))
        return dur

    def hs_send(self, end, raw, eop_bits=8, error=False, bit_ps=HS_BIT):
        """A complete high-speed packet leaves `end` now.  Returns its duration in ps."""
        now = self.sim.now
        self.hs_tx_begin(end, now)
        return self.hs_tx_finish(end, raw, now, eop_bits, error, bit_ps)


class RxPacket:
    __slots__ = ("t_sop", "t_se0", "t_end", "pkt", "error", "max_dev", "bit", "trans", "pre")

    def __repr__(self):
        return f"<Rx {self.pkt!r} err={self.error} @{self.t_sop}>"


class LineRx:
    """Bit-level full/low-speed receiver on a Bus.  Used by the host and device models
    and, as a passive tap, by the checkers.

    Events:
        sop         a packet started (J -> K), value = time
        packet      a packet ended (SE0 -> J), value = RxPacket
        long_se0    SE0 has lasted 2.5 us, value = time it began
        se0_end     an SE0 of 2.5 us or more ended, value = (t_start, t_end)
        keepalive   a lone short SE0 ended (low-speed keep-alive / stray EOP)
    """

    SE0_GLITCH = 20_000         # ps: SE0 shorter than this is a crossover, not a symbol

    def __init__(self, sim, bus, low_speed=False, bit_ps=None, keep=False):
        self.sim = sim
        self.bus = bus
        self.ls = low_speed
        self.J = J_LS if low_speed else J_FS
        self.K = K_LS if low_speed else K_FS
        self.bit = bit_ps or (LS_BIT if low_speed else FS_BIT)
        self.sop = Event()
        self.packet = Event()
        self.long_se0 = Event()
        self.se0_end = Event()
        self.keepalive = Event()
        self.mute = False
        self.keep = keep
        self.packets = []           # RxPacket, when keep
        self.resets = []            # (t_start, t_end)
        self._in_pkt = False
        self._lvl = "J"
        self._trans = []
        self._se0_since = None
        self._se0_id = 0
        self.alt_bit = None         # second bit time to try (low speed over a full-speed port)
        bus.listeners.append(self._on_bus)

    def detach(self):
        if self._on_bus in self.bus.listeners:
            self.bus.listeners.remove(self._on_bus)

    def _on_bus(self, dp, dm):
        t = self.sim.now
        if self.mute:
            self._in_pkt = False
            self._se0_since = None
            self._lvl = "J"
            return
        if dp == 0 and dm == 0:
            if self._se0_since is None:
                self._se0_since = t
                self._se0_id += 1
                self.sim.at(t + 2_500_000, self._check_long, self._se0_id, t)
            return
        if dp == 1 and dm == 1:
            return
        lvl = "K" if (dp, dm) == self.K else "J"
        if self._se0_since is not None:
            t0 = self._se0_since
            self._se0_since = None
            self._se0_id += 1
            if t - t0 >= self.SE0_GLITCH:
                if self._in_pkt:
                    self._in_pkt = False
                    self._finish(t0, t)
                elif t - t0 >= 2_500_000:
                    self.resets.append((t0, t))
                    self.se0_end.fire((t0, t))
                else:
                    self.keepalive.fire((t0, t))
                self._lvl = "J"
                if lvl == "J":
                    return
        if lvl != self._lvl:
            self._lvl = lvl
            if not self._in_pkt:
                if lvl == "K":
                    self._in_pkt = True
                    self._trans = [t]
                    self.sop.fire(t)
            else:
                self._trans.append(t)

    def _check_long(self, ident, t0):
        if ident == self._se0_id and self._se0_since == t0:
            self._in_pkt = False
            self.long_se0.fire(t0)

    def _decode(self, t_se0, bit, tr=None):
        tr = self._trans if tr is None else tr
        edges = tr + [t_se0]
        runs = []
        dev = 0
        for a, b in zip(edges, edges[1:]):
            n = int(round((b - a) / bit))
            e = abs((b - a) - n * bit)
            dev = max(dev, e)
            runs.append(n)
        # The last bit before the EOP may be stretched or shortened; real receivers
        # sample mid-bit, so only reject edges that are more than 0.4 bit out.
        if dev > 0.4 * bit:
            return None, f"edge {dev / bit:.2f} bit off", dev
        raw, err = uc.decode_runs(runs)
        return raw, err, dev

    def _decode_pre(self, t_se0):
        """Low-speed packet on a full-speed bus: a PRE (SYNC + PID at full speed, no
        EOP), at least four full-speed bit times of idle, then the packet at the
        low-speed bit rate.  Returns (raw, error, deviation) or None if it is not that."""
        tr = self._trans
        bit = self.bit
        m = None
        for i, t in enumerate(tr):
            n = (t - tr[0]) / bit
            if n > 16.5:
                break
            if abs(n - 16) < 0.4 and i + 1 < len(tr) and tr[i + 1] - t >= 3.5 * bit:
                m = i
                break
        if m is None:
            return None
        pre, _, dev = self._decode(tr[m], bit, tr[:m])
        if pre is None or len(pre) != 1 or pre[0] != uc.pid_byte(uc.PRE):
            return None
        raw, err, dev2 = self._decode(t_se0, self.alt_bit, tr[m + 1:])
        return raw, err, max(dev, dev2)

    def _finish(self, t_se0, t_end):
        raw, err, dev = self._decode(t_se0, self.bit)
        used = self.bit
        pre = False
        if raw is None and self.alt_bit:
            raw2, err2, dev2 = self._decode(t_se0, self.alt_bit)
            if raw2 is not None:
                raw, err, dev, used = raw2, err2, dev2, self.alt_bit
            else:
                r3 = self._decode_pre(t_se0)
                if r3 is not None:
                    raw, err, dev = r3
                    used = self.alt_bit
                    pre = True
        r = RxPacket()
        r.pre = pre
        r.t_sop = self._trans[0]
        r.trans = list(self._trans)
        r.t_se0 = t_se0
        r.t_end = t_end
        r.max_dev = dev
        r.bit = used
        r.error = err
        r.pkt = uc.Packet(raw) if raw is not None else None
        if r.pkt is not None and not r.pkt.ok:
            r.error = r.pkt.error
        if self.keep:
            self.packets.append(r)
        self.packet.fire(r)


class LinePort(LineRx):
    """Receiver plus a transmitter with its own bit clock, per-edge jitter and D+/D- skew."""

    def __init__(self, sim, bus, end, low_speed=False, bit_ps=None, rng=None,
                 skew_ps=0, jitter_ps=0):
        LineRx.__init__(self, sim, bus, low_speed, bit_ps)
        self.end = end
        self.rng = rng
        self.skew_ps = skew_ps
        self.jitter_ps = jitter_ps
        self.tx_bit = self.bit
        self.transmitting = False

    def _edge(self, val):
        """Drive a new differential state; the two wires may switch a little apart."""
        bus = self.bus
        cur = bus.drv[self.end]
        s = self.rng.randint(-self.skew_ps, self.skew_ps) if (self.skew_ps and self.rng) else 0
        if s == 0 or cur is None or cur == SE0 or val == SE0 or cur == val:
            bus.drive(self.end, val)
            return
        mid = (val[0], cur[1]) if s > 0 else (cur[0], val[1])
        bus.drive(self.end, mid)
        self.sim.at(self.sim.now + abs(s), self._edge2, val, mid)

    def _edge2(self, val, mid):
        if self.bus.drv[self.end] == mid:
            self.bus.drive(self.end, val)

    def send(self, raw, bit_ps=None, eop=True, hold_j=True):
        """Generator: transmit one packet.  Returns the time of the EOP's SE0 -> J edge
        (or the end of the last bit when eop is False, as for a PRE)."""
        sim = self.sim
        bit = bit_ps or self.tx_bit
        J, K = self.J, self.K
        levels = uc.encode_levels(raw)
        self.transmitting = True
        self.mute = True
        t0 = sim.now
        prev = None
        for i, k in enumerate(levels):
            if k != prev:
                t = t0 + i * bit
                if self.jitter_ps and self.rng and i:
                    t += self.rng.randint(-self.jitter_ps, self.jitter_ps)
                if t > sim.now:
                    yield t - sim.now
                self._edge(K if k else J)
                prev = k
        t = t0 + len(levels) * bit
        yield t - sim.now
        if not eop:
            self.bus.drive(self.end, J)
            self._release_at = t
            return t
        self.bus.drive(self.end, SE0)
        yield 2 * bit
        self.bus.drive(self.end, J)
        t_eop = sim.now
        if hold_j:
            yield bit
        self.bus.drive(self.end, None)
        self.transmitting = False
        self.mute = False
        self._lvl = "J"
        return t_eop

    def release(self):
        self.bus.drive(self.end, None)
        self.transmitting = False
        self.mute = False
        self._lvl = "J"


class HsPort:
    """Packet-level high-speed port for the host and device models.

    Same face as LinePort: `sop` and `packet` events, `send()`.  Times are those on the
    wire: `sop` fires when the first bit of SYNC appears, `packet` when the EOP ends.
    """

    def __init__(self, sim, bus, end):
        self.sim = sim
        self.bus = bus
        self.end = end
        self.bit = HS_BIT
        self.tx_bit = HS_BIT
        self.sop = Event()
        self.packet = Event()
        self.active = False
        self.mute = False
        self.transmitting = False
        bus.hs_listeners.append(self._on_hs)

    def detach(self):
        if self._on_hs in self.bus.hs_listeners:
            self.bus.hs_listeners.remove(self._on_hs)

    def _on_hs(self, kind, end, payload):
        if end == self.end or not self.active:
            return
        sim = self.sim
        if kind == "sop":
            sim.at(max(sim.now, payload), self.sop.fire, payload)
        elif kind == "packet":
            raw, t_start, dur, error, _bit = payload
            sim.at(max(sim.now, t_start + dur), self._deliver, raw, t_start, t_start + dur, error)

    def _deliver(self, raw, t_start, t_end, error):
        if not self.active:
            return
        r = RxPacket()
        r.pre = False
        r.t_sop = t_start
        r.t_se0 = t_end
        r.t_end = t_end
        r.max_dev = 0
        r.bit = HS_BIT
        r.trans = []
        r.pkt = uc.Packet(raw)
        r.error = "transmit error" if error else (None if r.pkt.ok else r.pkt.error)
        self.packet.fire(r)

    def send(self, raw, eop_bits=8, **_):
        """Generator: transmit one packet; returns the time its EOP ends."""
        self.transmitting = True
        dur = self.bus.hs_send(self.end, raw, eop_bits, bit_ps=self.tx_bit)
        yield dur
        self.transmitting = False
        return self.sim.now

    def release(self):
        self.transmitting = False
