"""Test bench: host model - bus H - PHY H - relay (compiled RTL) - PHY D - bus D - device model.

`direct=True` leaves the relay out and joins host and device with one wire pair, which
is the reference every relay result is compared against.
"""

import random

from build_model import build
from kernel import Sim, Dut, T60
from ulpi_phy import UlpiPhy
from usbline import Bus, LineRx, FS_BIT, LS_BIT
from usbhost import Host
from usbdev import make_mouse
from usbdevice import UsbDevice
from usbline import HS_BIT
import usbcodec as uc

US = 1_000_000
MS = 1_000_000_000

# Relay timing parameters, in 60 MHz cycles.  REAL is what the FPGA is built with.
REAL = {}
# FAST shortens only the waits that have nothing to do with USB protocol timing.
FAST = dict(T_PHY_RESET=60, T_PHY_BOOT=600, T_SETTLE=600, T_ATTACH=12000, T_DETACH=240,
            T_PROBE=30000)

# High-speed tests keep every chirp / reset time at its real value.
HSFAST = dict(T_PHY_RESET=60, T_PHY_BOOT=600, T_SETTLE=600, T_ATTACH=12000, T_DETACH=240)

# Host timing for the quick tests (the relay does not care how long a reset lasts).
HOST_FAST = dict(t_debounce=300 * US, t_reset=400 * US, t_recovery=200 * US)
HOST_HS = dict(t_debounce=300 * US, t_reset=15 * MS, t_recovery=1 * MS, hs_capable=True)


class Bench:
    def __init__(self, low_speed=False, seed=1, params=FAST, direct=False,
                 host_kw=None, dev_kw=None, phy_kw=None, func=None, tree=None):
        self.rng = random.Random(seed)
        self.low_speed = low_speed
        self.direct = direct
        self.bit = LS_BIT if low_speed else FS_BIT
        hk = dict(HOST_FAST)
        hk.update(host_kw or {})
        if direct:
            self.sim = Sim(None)
            self.bus_h = self.bus_d = Bus(self.sim, "bus")
            self.phys = []
        else:
            self.dut = Dut(build(params))
            self.sim = Sim(self.dut)
            self.bus_h = Bus(self.sim, "H")
            self.bus_d = Bus(self.sim, "D")
            pk = phy_kw or {}
            self.phy_h = UlpiPhy(self.sim, "PHY-H", self.bus_h, 1, 0, 0, self.rng, **pk)
            self.phy_d = UlpiPhy(self.sim, "PHY-D", self.bus_d, 0, 10, 17, self.rng, **pk)
            self.phys = [self.phy_h, self.phy_d]
            self.sim.reset_dut()
        self.host = Host(self.sim, self.bus_h, 0, self.rng, **hk)
        dk = dev_kw or {}
        if tree is not None:
            # a hub with devices behind it instead of a single device
            from usbhub import HubTreeDevice
            self.func = tree.func
            self.dev = HubTreeDevice(self.sim, self.bus_d, 1, tree, self.rng, **dk)
        else:
            self.func = func or make_mouse(low_speed, hs_capable=dk.get("hs_capable", False))
            self.dev = UsbDevice(self.sim, self.bus_d, 1, self.func, low_speed, self.rng, **dk)
        self.tap_h = None
        self.tap_d = None

    def taps(self, low_speed=None):
        """Start recording every packet on both buses (call once the speed is known)."""
        ls = self.low_speed if low_speed is None else low_speed
        for t in (self.tap_h, self.tap_d):
            if t is not None:
                t.detach()
        self.tap_h = LineRx(self.sim, self.bus_h, ls, keep=True)
        self.tap_d = self.tap_h if self.direct else LineRx(self.sim, self.bus_d, ls, keep=True)
        if not ls:
            # a full-speed bus can carry low-speed packets too (behind a hub)
            self.tap_h.alt_bit = LS_BIT
            self.tap_d.alt_bit = LS_BIT

    def run(self, gen, max_ps, name="test"):
        proc = self.sim.spawn(gen, name)
        self.sim.run(max_ps, until=proc)
        if proc.done:
            self.sim.run(20 * US)           # let the last packet finish crossing the relay
        for b in (self.bus_h, self.bus_d):
            b.finish()
        if not proc.done:
            raise AssertionError(f"{name}: not finished after {max_ps / MS:.1f} ms of bus time "
                                 f"(relay state {self.status()})")
        return proc.result

    def status(self):
        if self.direct:
            return {}
        o = self.sim.pins_out
        return dict(attached=(o >> 35) & 1, running=(o >> 36) & 1, ls=(o >> 37) & 1,
                    dir=(o >> 38) & 3, ctrl=(o >> 40) & 63, hs=(o >> 46) & 1,
                    dev_hs=(o >> 47) & 1, drop_down=(o >> 48) & 255, drop_up=(o >> 56) & 255)

    # ---- checks ------------------------------------------------------------------
    def contention(self, min_ps=0):
        out = []
        for b in ((self.bus_h,) if self.direct else (self.bus_h, self.bus_d)):
            out += [(b.name,) + c for c in b.contention if c[1] - c[0] > min_ps]
        return out

    def phy_errors(self):
        return [e for p in self.phys for e in p.errors]

    def assert_clean(self, allow_timeouts=0):
        assert not self.phy_errors(), self.phy_errors()[:5]
        assert not self.contention(), self.contention()[:5]
        assert self.host.timeouts <= allow_timeouts, self.host.log[-5:]
        assert self.host.crc_errors == 0, self.host.log[-5:]
        for p in self.phys:
            assert p.pin_fight_cycles == 0, (p.name, "pin fight", p.pin_fight_cycles)

    def compare_buses(self):
        """Every packet on one bus must appear, byte for byte, on the other.
        Returns timing statistics for the relay."""
        a, b = self.tap_h.packets, self.tap_d.packets
        bad_a = [p for p in a if p.error]
        bad_b = [p for p in b if p.error]
        assert not bad_a and not bad_b, (bad_a[:3], bad_b[:3])
        ra = [(p.pkt.raw, p.pre) for p in a]
        rb = [(p.pkt.raw, p.pre) for p in b]
        if ra != rb:
            for i, (x, y) in enumerate(zip(ra, rb)):
                if x != y:
                    raise AssertionError(f"packet {i} differs: host side {x[0].hex()} device side {y[0].hex()}")
            raise AssertionError(f"packet count differs: host side {len(ra)}, device side {len(rb)}")
        st = dict(packets=len(ra), down=[], up=[], eop_err=0, dev_bits=0.0)
        for x, y in zip(a, b):
            src, dst = (x, y) if x.t_sop <= y.t_sop else (y, x)
            key = "down" if src is x else "up"
            ds = [d - s for s, d in zip(src.trans, dst.trans)]
            ds.append(dst.t_se0 - src.t_se0)
            ds.append(dst.t_end - src.t_end)
            st[key].extend(ds)
            st["eop_err"] = max(st["eop_err"], abs((dst.t_end - dst.t_se0) - (src.t_end - src.t_se0)))
            st["dev_bits"] = max(st["dev_bits"], x.max_dev / x.bit, y.max_dev / y.bit)
        return st


def compare_hs(b, since=0):
    """High speed: every packet sent on one bus must be re-sent, byte for byte, on the
    other.  Returns the relay delay in bit times (start-of-packet to start-of-packet and
    end-of-packet to end-of-packet), per direction."""
    h = [x for x in b.bus_h.hs_log if x[0] >= since]
    d = [x for x in b.bus_d.hs_log if x[0] >= since]
    bad = [x for x in h + d if x[4]]
    assert not bad, ("transmit errors", bad[:3])
    rh = [x[3] for x in h]
    rd = [x[3] for x in d]
    if rh != rd:
        for i, (x, y) in enumerate(zip(rh, rd)):
            if x != y:
                raise AssertionError(f"HS packet {i} differs: host side {x.hex()} device side {y.hex()}")
        raise AssertionError(f"HS packet count differs: host side {len(rh)}, device side {len(rd)}")
    st = dict(packets=len(rh), down_sop=[], down_eop=[], up_sop=[], up_eop=[], pids={})
    for x, y in zip(h, d):
        # host-originated packets leave end 0 of bus H; device-originated leave end 1 of bus D
        down = x[2] == 0
        assert y[2] == (0 if down else 1), "packet seen leaving the wrong end"
        src, dst = (x, y) if down else (y, x)
        k = "down" if down else "up"
        st[k + "_sop"].append((dst[0] - src[0]) / HS_BIT)
        # compare ends without the EOP (a forwarded SOF gets the long host EOP)
        st[k + "_eop"].append(((dst[1] - src[1]) / HS_BIT))
        name = uc.PID_NAMES.get(x[3][0] & 0xF, "?")
        st["pids"][name] = st["pids"].get(name, 0) + 1
    return st


def summarize(st, bit):
    def rng_(v):
        return (min(v) / 1000.0, max(v) / 1000.0) if v else (0.0, 0.0)
    d0, d1 = rng_(st["down"])
    u0, u1 = rng_(st["up"])
    return dict(packets=st["packets"],
                down_ns=(d0, d1), up_ns=(u0, u1),
                down_bits=d1 * 1000 / bit, up_bits=u1 * 1000 / bit,
                jitter_ns=max(d1 - d0, u1 - u0),
                eop_err_ns=st["eop_err"] / 1000.0,
                worst_edge_bits=st["dev_bits"])
