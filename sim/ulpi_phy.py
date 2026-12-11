"""Behavioural model of a ULPI USB PHY (written from the ULPI 1.1 specification).

Covers what the relay uses:
  * synchronous mode: immediate register writes, RXCMDs, DIR/NXT/STP handshaking,
    turnaround cycles, NXT throttling, writes aborted by an RXCMD
  * Function Control / OTG Control -> pull-ups, pull-downs, terminations, driver enable
  * 6-pin FS/LS serial mode: entry through Interface Control, exit through STP
  * high-speed receive and transmit with pipeline delays, chirp, host disconnect

The model checks the link (the FPGA) as it goes and records every protocol violation in
`errors`; tests assert that list is empty.
"""

import usbcodec as uc
from kernel import T60
from usbline import HS_BIT, SE0

REG_FUNC_CTRL, REG_IFACE_CTRL, REG_OTG_CTRL = 0x04, 0x07, 0x0A


class UlpiPhy:
    def __init__(self, sim, name, bus, end, in_shift, out_shift, rng,
                 tx_delay_ps=6_000, rx_delay_ps=6_000,
                 nxt_throttle=0.0, abort_prob=0.0, dir_in_serial=True,
                 hs_rx_delay=6, hs_tx_start=2, hs_tx_end=3, hs_rx_end=6, rx_end_rxcmd=True,
                 rst_bit=34):
        self.sim = sim
        self.name = name
        self.bus = bus
        self.end = end
        self.in_shift = in_shift
        self.out_shift = out_shift
        self.rng = rng
        self.tx_delay = tx_delay_ps
        self.rx_delay = rx_delay_ps
        self.nxt_throttle = nxt_throttle
        self.abort_prob = abort_prob
        self.dir_in_serial = dir_in_serial
        self.hs_rx_delay = hs_rx_delay      # clocks: SYNC on the bus -> first ULPI activity
        self.hs_tx_start = hs_tx_start      # clocks: TXCMD accepted -> SYNC on the bus
        self.hs_tx_end = hs_tx_end
        self.hs_rx_end = hs_rx_end
        self.rst_bit = rst_bit

        self.errors = []
        self.writes = []                    # (time, addr, value)
        self.pin_fight_cycles = 0
        self.float_cycles = 0
        self.rxcmd_count = 0
        self.aborted_writes = 0
        self.serial_entries = 0

        self.mode = "reset"
        self.dir = 1
        self.nxt = 0
        self.mask = 0                       # data bits the PHY drives
        self.val = 0
        self.data_seen = 0
        self._last_f = None

        self._reg_defaults()
        self.st = "idle"
        self.rxcmd_pending = False
        self.rx_dp = 0
        self.rx_dm = 0
        self.rx_rcv = 0
        self._garb = 0
        self._tx_state = None
        self._boot = 0
        self._ser_cnt = None
        self._exit_cnt = 0

        # high speed
        self.hs_rxq = []                    # packets arriving from the bus
        self.hs_rx = None
        self.hs_tx = None
        self.rxevent = 0
        self.host_disc = False
        self.hs_squelch_until = 0
        self.rxcmd_log = []                 # (time, RXCMD byte, function control)
        self.hs_ignored = 0                 # HS packets that arrived while not in HS mode
        self.hs_rx_count = 0
        self.hs_tx_count = 0
        self.host_disc_reports = 0
        self.rx_end_rxcmd = rx_end_rxcmd
        self.tx_cmd = 0
        self.tx_tail = 0
        self.tx_sof = False
        # adding faults for tests: {byte index: extra clocks from that byte on},
        # applied to the next packet received.  A real PHY cannot do this (bytes
        # arrive at the wire's rate); it is here to make the relay run dry.
        self.hs_rx_stall_next = None

        bus.listeners.append(self._on_bus)
        bus.hs_listeners.append(self._on_hs)
        sim.clk60_fns.append(self.clock)
        sim.out_fns.append(self._on_dut_out)
        self._apply_analog()
        self._update_pins()

    # ---- helpers -----------------------------------------------------------------
    def _reg_defaults(self):
        self.func_ctrl = 0x41
        self.iface_ctrl = 0x00
        self.otg_ctrl = 0x06
        self.regs = {}

    def err(self, msg):
        self.errors.append((self.sim.now, self.name, msg))

    @property
    def xcvr(self):
        return self.func_ctrl & 3

    @property
    def term(self):
        return (self.func_ctrl >> 2) & 1

    @property
    def opmode(self):
        return (self.func_ctrl >> 3) & 3

    def _apply_analog(self):
        bus, end = self.bus, self.end
        if self.mode in ("reset",):
            bus.set_pull(end, 0, 0, 1, 1)
            bus.set_hs_term(end, False)
            bus.drive(end, None)
            bus.set_hs_chirp(end, None)
            return
        dppd = (self.otg_ctrl >> 1) & 1
        dmpd = (self.otg_ctrl >> 2) & 1
        if self.opmode == 1:
            pu_dp = pu_dm = 0
        else:
            pu_dp = self.term and self.xcvr in (0, 1, 3) and not dppd
            pu_dm = self.term and self.xcvr == 2 and not dmpd
        bus.set_pull(end, pu_dp, pu_dm, dppd, dmpd)
        bus.set_hs_term(end, self.xcvr == 0 and self.term == 0 and self.opmode in (0, 2))

    def _link(self):
        f = (self.sim.pins_out >> self.out_shift) & 0x1FFFF
        return f & 0xFF, (f >> 8) & 0xFF, (f >> 16) & 1

    def _update_pins(self):
        o, oe, _ = self._link()
        m = self.mask
        if m & oe:
            self.pin_fight_cycles += 1
        v = (self.val & m) | (o & oe & ~m) | (self.data_seen & ~m & ~oe)
        self.data_seen = v & 0xFF
        self.sim.set_in(self.in_shift, 10, self.data_seen | (self.dir << 8) | (self.nxt << 9))

    def linestate(self):
        """UTMI line state as reported in an RXCMD."""
        bus = self.bus
        if self.xcvr == 0:
            if self.opmode == 2 or self.term:           # chirp: high-speed receivers
                if bus.hs_level == "K":
                    return 2
                if bus.hs_level == "J":
                    return 1
                if self.term:
                    return bus.dp | (bus.dm << 1)
                return 0
            busy = self.sim.now < self.hs_squelch_until or bus.hs_level is not None
            return 1 if busy else 0                     # !squelch
        return bus.dp | (bus.dm << 1)

    def rxcmd(self, event=None):
        ev = self.rxevent if event is None else event
        v = self.linestate() | 0x0C | (ev << 4)
        if len(self.rxcmd_log) < 4000:
            self.rxcmd_log.append((self.sim.now, v, self.func_ctrl))
        return v

    # ---- bus side ----------------------------------------------------------------
    def _on_bus(self, dp, dm):
        if self.mode == "serial":
            self.sim.at(self.sim.now + self.rx_delay, self._rx_apply, dp, dm)
        elif self.mode == "sync":
            self.sim.at(self.sim.now + 2 * 16_668, self._flag_rxcmd)

    def _flag_rxcmd(self):
        if self.mode == "sync":
            self.rxcmd_pending = True

    def _rx_apply(self, dp, dm):
        if self.mode != "serial":
            return
        self.rx_dp, self.rx_dm = dp, dm
        self._garb += 1
        if dp != dm:
            self.rx_rcv = dp
        else:
            # differential receiver output is undefined while both lines sit together
            self.sim.at(self.sim.now + 20_000, self._garbage, self._garb, 40)
        self._serial_pins()

    def _garbage(self, gen, left):
        if gen != self._garb or self.mode != "serial":
            return
        self.rx_rcv ^= self.rng.getrandbits(1)
        self._serial_pins()
        if left:
            self.sim.at(self.sim.now + self.rng.randint(5_000, 30_000), self._garbage, gen, left - 1)

    def _serial_pins(self):
        self.val = (self.rx_dp << 4) | (self.rx_dm << 5) | (self.rx_rcv << 6)
        self._update_pins()

    def _on_dut_out(self, new, old):
        f = (new >> self.out_shift) & 0x1FFFF
        rst = (new >> self.rst_bit) & 1
        if f == self._last_f and rst == (self.mode == "reset"):
            return
        self._last_f = f
        if rst and self.mode != "reset":
            self._enter_reset()
        if self.mode == "serial":
            o, oe = f & 0xFF, (f >> 8) & 0xFF
            if oe & 0xF8:
                self.err(f"link drives DATA[7:3] in serial mode (oe={oe:02x})")
            if (oe & 7) != 7:
                self.float_cycles += 1
            tx = (o & 1, (o >> 1) & 1, (o >> 2) & 1)
            if tx != self._tx_state:
                self._tx_state = tx
                self.sim.at(self.sim.now + self.tx_delay, self._tx_apply, tx)
        self._update_pins()

    def _tx_apply(self, tx):
        if self.mode != "serial":
            return
        en, dat, se0 = tx
        if not en or self.opmode != 0:
            self.bus.drive(self.end, None)
        elif se0:
            self.bus.drive(self.end, SE0)
        else:
            self.bus.drive(self.end, (1, 0) if dat else (0, 1))

    def _enter_reset(self):
        self.mode = "reset"
        self._reg_defaults()
        self.dir = 1
        self.nxt = 0
        self.mask = 0
        self.st = "idle"
        self._ser_cnt = None
        self._tx_state = None
        self.hs_rx = None
        self.hs_tx = None
        self.hs_rxq = []
        self.host_disc = False
        self.rxevent = 0
        self._apply_analog()

    # ---- synchronous side: called at every 60 MHz rising edge ---------------------
    def clock(self):
        po = self.sim.pins_out
        f = (po >> self.out_shift) & 0x1FFFF
        rst = (po >> self.rst_bit) & 1
        mode = self.mode

        # fast paths: nothing happening on the interface
        if not rst:
            if mode == "serial":
                if f & 0x10000:
                    self.mode = "exit"
                    self._exit_cnt = self.rng.randint(1, 3)
                return
            if (mode == "sync" and f == 0xFF00 and self.st == "idle" and not self.rxcmd_pending
                    and not self.hs_rxq and self._ser_cnt is None):
                return

        o, oe, stp = f & 0xFF, (f >> 8) & 0xFF, f >> 16

        if rst:
            if mode != "reset":
                self._enter_reset()
                self._update_pins()
            return

        if mode == "serial":
            if stp:
                self.mode = "exit"
                self._exit_cnt = self.rng.randint(1, 3)
            return

        if mode == "reset":
            self.mode = "boot"
            self._boot = self.rng.randint(20, 60)
            self._apply_analog()
            return

        if mode == "boot":
            self._boot -= 1
            if self._boot <= 0:
                self.mode = "sync"
                self.dir = 0
                self.st = "turn"
                self.rxcmd_pending = True
                self._update_pins()
            return

        if mode == "exit":
            self._exit_cnt -= 1
            if self._exit_cnt <= 0:
                self.bus.drive(self.end, None)
                self._tx_state = None
                self.dir = 0
                self.mask = 0
                self.mode = "exit2"
                self._update_pins()
            return

        if mode == "exit2":
            if not stp:
                self.mode = "sync"
                self.st = "idle"
                self.iface_ctrl &= ~3
                self.rxcmd_pending = True
            return

        # ---- synchronous mode ----
        d = o & oe
        if self.dir == 0 and oe != 0xFF and self.st != "turn":
            self.float_cycles += 1
        self._sync_step(d, stp)
        self._update_pins()

    def _start_rxcmd(self):
        self.rxcmd_pending = False
        self.rxcmd_count += 1
        self.dir = 1
        self.nxt = 0
        self.mask = 0
        self.st = "rxcmd_ta"

    def _sync_step(self, d, stp):
        st = self.st
        rng = self.rng

        if st.startswith("hs_"):
            return self._hs_step(st, d, stp)

        # a packet arriving from the bus takes the interface over
        if self.hs_rxq and st in ("idle", "turn", "w_wait") and self._ser_cnt is None:
            if self.sim.now >= self.hs_rxq[0]["avail"][0] - 2 * T60:
                return self._hs_rx_begin(st)

        if st == "turn":                    # cycle after DIR dropped
            self.st = "idle"
            return

        if st == "idle":
            if self._ser_cnt is not None:
                self._ser_cnt -= 1
                if self._ser_cnt <= 0:
                    self._ser_cnt = None
                    if self.dir_in_serial:
                        self.dir = 1
                    self.nxt = 0
                    self.mask = 0
                    self.st = "ser_ta"
                return
            if self.rxcmd_pending:
                return self._start_rxcmd()
            if stp:
                self.err("STP while idle in synchronous mode")
            if d == 0:
                return
            if (d & 0xC0) == 0x80:
                self.w_cmd = d
                self.w_addr = d & 0x3F
                self.w_wait = rng.randint(0, 3) if rng.random() < self.nxt_throttle else 0
                self.st = "w_wait"
                return self._sync_step(d, stp)
            if (d & 0xC0) == 0x40:
                return self._hs_tx_begin(d)
            self.err(f"unexpected TXCMD {d:02x}")
            return

        if st == "ser_ta":
            self.mode = "serial"
            self.serial_entries += 1
            self.mask = 0xF8
            self.rx_dp, self.rx_dm = self.bus.dp, self.bus.dm
            self.rx_rcv = self.rx_dp if self.rx_dp != self.rx_dm else 0
            self.val = (self.rx_dp << 4) | (self.rx_dm << 5) | (self.rx_rcv << 6)
            self._tx_state = None
            self._last_f = None
            return

        if st == "rxcmd_ta":
            self.mask = 0xFF
            if self.host_disc:
                self.host_disc = False
                self.host_disc_reports += 1
                self.val = self.rxcmd(2)        # HostDisconnect
            else:
                self.val = self.rxcmd()
            self.st = "rxcmd_d"
            self._rxcmd_len = rng.randint(1, 2)
            return

        if st == "rxcmd_d":
            self._rxcmd_len -= 1
            if self._rxcmd_len <= 0:
                self.dir = 0
                self.mask = 0
                self.st = "turn"
            else:
                self.val = self.rxcmd()
            return

        if st == "w_wait":
            if d != self.w_cmd:
                self.err(f"TXCMD changed before NXT ({self.w_cmd:02x} -> {d:02x})")
                self.st = "idle"
                return
            if self.rxcmd_pending or rng.random() < self.abort_prob:
                self.aborted_writes += 1
                return self._start_rxcmd()
            if self.w_wait > 0:
                self.w_wait -= 1
                return
            self.nxt = 1
            self.st = "w_acc"
            return

        if st == "w_acc":                   # NXT was high: TXCMD accepted at this edge
            if d != self.w_cmd:
                self.err("TXCMD not held while NXT high")
            if rng.random() < self.abort_prob:
                self.aborted_writes += 1
                return self._start_rxcmd()
            if rng.random() < self.nxt_throttle:
                self.nxt = 0
                self.st = "w_dwait"
            else:
                self.st = "w_data"
            return

        if st == "w_dwait":
            self.w_hold = d
            self.nxt = 1
            self.st = "w_data"
            return

        if st == "w_data":                  # NXT was high: data accepted at this edge
            self.w_val = d
            self.nxt = 0
            self.st = "w_stp"
            return

        if st == "w_stp":
            if not stp:
                self.err("no STP after register write data")
            else:
                self._write_reg(self.w_addr, self.w_val)
            self.st = "idle"
            return

        self.err(f"model stuck in {st}")
        self.st = "idle"

    def _write_reg(self, addr, v):
        self.writes.append((self.sim.now, addr, v))
        base = {0x04: "func_ctrl", 0x05: "func_ctrl", 0x06: "func_ctrl",
                0x07: "iface_ctrl", 0x08: "iface_ctrl", 0x09: "iface_ctrl",
                0x0A: "otg_ctrl", 0x0B: "otg_ctrl", 0x0C: "otg_ctrl"}.get(addr)
        if base is None:
            self.regs[addr] = v
            return
        cur = getattr(self, base)
        off = (addr - 4) % 3
        new = v if off == 0 else (cur | v if off == 1 else cur & ~v)
        setattr(self, base, new & 0xFF)
        if base == "func_ctrl":
            if not new & 0x40:
                self.err("SuspendM cleared: PHY would enter low-power mode")
            self.func_ctrl &= ~0x20          # Reset bit self-clears
        if base == "iface_ctrl" and new & 3:
            if new & 2:
                self.err("3-pin serial mode requested; model implements 6-pin")
            self._ser_cnt = self.rng.randint(5, 8)
        self._apply_analog()
        self.rxcmd_pending = self.rxcmd_pending or base != "iface_ctrl"

    # ---- high speed -------------------------------------------------------------
    #
    # Receive: bytes become available on ULPI `hs_rx_delay` clocks after they have gone
    # past on the wire (SYNC detection, de-serialising, bit un-stuffing).  DIR rises two
    # clocks before the first byte.  NXT drops whenever the next byte has not arrived
    # yet, which is how bit stuffing shows up.  The end of the packet is reported
    # `hs_rx_end` clocks after the EOP.
    #
    # Transmit: SYNC starts `hs_tx_start` clocks after the TXCMD is accepted.  One byte
    # can wait in a holding register; NXT is high whenever that register is empty.
    def _hs_mode(self):
        return self.mode == "sync" and self.xcvr == 0 and self.opmode == 0 and self.term == 0

    def _on_hs(self, kind, end, payload):
        if end == self.end:
            return
        if kind == "chirp":
            if self.mode == "sync":
                self.sim.at(self.sim.now + 2 * T60, self._flag_rxcmd)
            return
        if kind != "packet":
            return
        raw, t_start, dur, error, bit = payload
        if not self._hs_mode():
            self.hs_ignored += 1
            return
        c = uc.StuffCounter()
        avail = []
        stall, self.hs_rx_stall_next = self.hs_rx_stall_next or {}, None
        extra = 0
        for i, b in enumerate(raw):
            c.add(b)
            extra += stall.get(i, 0)
            avail.append(t_start + (32 + c.bits) * bit + (self.hs_rx_delay + extra) * T60)
        self.hs_rxq.append(dict(raw=raw, avail=avail, i=0, t_end=t_start + dur + extra * T60,
                                error=error, endcmd=False))
        self.hs_squelch_until = max(self.hs_squelch_until, t_start + dur)
        self.hs_rx_count += 1

    def _hs_rx_begin(self, st):
        if st == "w_wait":
            self.aborted_writes += 1
        self.hs_rx = self.hs_rxq.pop(0)
        self.rxevent = 1
        self.dir = 1
        self.nxt = 1                        # DIR and NXT together: receive is starting
        self.mask = 0
        self.st = "hs_rx_ta"

    def _hs_tx_begin(self, d):
        if self.opmode == 2:
            if d & 0xF:
                self.err(f"chirp transmit with a PID ({d:02x})")
            self.tx_cmd = d
            self.nxt = 1
            self.st = "hs_ch_acc"
            return
        if not self._hs_mode():
            self.err(f"transmit TXCMD {d:02x} while not in high-speed mode "
                     f"(function control {self.func_ctrl:02x})")
            return
        self.tx_cmd = d
        self.nxt = 1
        self.st = "hs_tx_acc"

    def _hs_step(self, st, d, stp):
        now = self.sim.now

        # ---- receive ----
        if st == "hs_rx_ta":
            self.mask = 0xFF
            self.nxt = 0
            self.val = self.rxcmd(1)        # RxActive
            self.st = "hs_rx"
            return

        if st == "hs_rx":
            q = self.hs_rx
            i = q["i"]
            raw = q["raw"]
            if i < len(raw) and now >= q["avail"][i]:
                self.nxt = 1
                self.val = raw[i]
                q["i"] = i + 1
                return
            self.nxt = 0
            if q["error"] and i >= len(raw) and not q.get("errcmd"):
                q["errcmd"] = True
                self.val = self.rxcmd(3)                # RxActive + RxError
                return
            if i >= len(raw) and now >= q["t_end"] + self.hs_rx_end * T60:
                if self.rx_end_rxcmd and not q["endcmd"]:
                    q["endcmd"] = True
                    self.val = self.rxcmd(0)            # RxActive low
                    return
                self.dir = 0
                self.mask = 0
                self.hs_rx = None
                self.rxevent = 0
                self.st = "turn"
                return
            self.val = self.rxcmd(3 if (q["error"] and i >= len(raw)) else 1)
            return

        # ---- chirp ----
        if st == "hs_ch_acc":
            self.st = "hs_ch"
            return

        if st == "hs_ch":
            if stp:
                self.bus.set_hs_chirp(self.end, None)
                self.nxt = 0
                self.st = "idle"
                self.rxcmd_pending = True
                return
            if d == 0x00:
                self.bus.set_hs_chirp(self.end, "K")
            elif d == 0xFF:
                self.bus.set_hs_chirp(self.end, "J")
            else:
                self.err(f"chirp data {d:02x} is neither K (00) nor J (ff)")
            return

        # ---- transmit ----
        if st == "hs_tx_acc":               # NXT was high: TXCMD accepted at this edge
            if d != self.tx_cmd:
                self.err("TXCMD not held while NXT high")
            t_sync = now + self.hs_tx_start * T60
            self.bus.hs_tx_begin(self.end, t_sync)
            pidb = uc.pid_byte(self.tx_cmd & 0xF)
            c = uc.StuffCounter()
            c.add(pidb)
            self.hs_tx = dict(bytes=[pidb], t_sync=t_sync, cnt=c, hold=None,
                              need=t_sync + (32 + c.bits) * HS_BIT)
            self.nxt = 1
            self.st = "hs_tx"
            return

        if st == "hs_tx":
            tx = self.hs_tx
            if stp:
                if tx["hold"] is not None:
                    tx["bytes"].append(tx["hold"])
                raw = bytes(tx["bytes"])
                host = (self.otg_ctrl >> 1) & 1
                sof = (raw[0] & 0xF) == uc.SOF and host
                dur = self.bus.hs_tx_finish(self.end, raw, tx["t_sync"], 40 if sof else 8, d != 0)
                self.hs_tx_count += 1
                self.tx_tail = tx["t_sync"] + dur + self.hs_tx_end * T60
                self.tx_sof = sof
                self.hs_tx = None
                self.nxt = 0
                self.st = "hs_tx_tail"
                return
            if self.nxt:                    # NXT was high: this byte is taken
                tx["hold"] = d
            if tx["hold"] is not None and now + T60 > tx["need"]:
                b = tx["hold"]
                tx["hold"] = None
                tx["bytes"].append(b)
                tx["cnt"].add(b)
                tx["need"] = tx["t_sync"] + (32 + tx["cnt"].bits) * HS_BIT
            self.nxt = 1 if tx["hold"] is None else 0
            return

        if st == "hs_tx_tail":
            if now >= self.tx_tail:
                self.st = "idle"
                # a host-mode PHY checks for a missing far-end termination during the
                # long EOP of each SOF it sends
                if self.tx_sof and not self.bus.hs_term[1 - self.end]:
                    self.host_disc = True
                    self.rxcmd_pending = True
            return

        self.err(f"model stuck in {st}")
        self.st = "idle"
