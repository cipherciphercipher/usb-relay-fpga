"""Simulation helpers for rtl/uart_link.v (the CH343 serial link).

The module is compiled on its own with yosys CXXRTL (cached in build/, keyed on the RTL and
the parameters) and stepped one clock at a time from Python.  The PC side of the CH343 is
modelled as a UART line: `LineDriver` drives uart_rx from a list of bytes at any baud rate
(with an optional rate error, RTS-style pausing and hand-made bit patterns), and `decode`
turns the recorded uart_tx waveform back into bytes.
"""

import ctypes
import hashlib
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from build_model import _runtime_dir, _tool, LIB_EXT   # noqa: E402
from kernel import _Obj                                 # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
RTL = ROOT / "rtl" / "uart_link.v"
BUILD = ROOT / "build"
CLK_HZ = 60_000_000

MAKCU_4M = bytes([0xDE, 0xAD, 0x05, 0x00, 0xA5, 0x00, 0x09, 0x3D, 0x00])


def makcu_frame(baud):
    """The MAKCU baud-change frame for `baud` bit/s."""
    return bytes([0xDE, 0xAD, 0x05, 0x00, 0xA5]) + int(baud).to_bytes(4, "little")


def build(params=None):
    params = dict(params or {})
    h = hashlib.sha256(RTL.read_bytes())
    h.update(repr(sorted(params.items())).encode())
    tag = h.hexdigest()[:16]
    BUILD.mkdir(exist_ok=True)
    dll = BUILD / f"uart_{tag}{LIB_EXT}"
    if dll.exists():
        return dll
    cc = BUILD / f"uart_{tag}.cc"
    rel = lambda p: p.relative_to(ROOT).as_posix()
    script = "; ".join(
        [f"read_verilog -defer {rel(RTL)}"]
        + [f"chparam -set {k} {v} uart_link" for k, v in sorted(params.items())]
        + ["hierarchy -top uart_link", "proc", "flatten", "opt_clean",
           f"write_cxxrtl -O6 {rel(cc)}"])
    r = subprocess.run([_tool("yowasp-yosys"), "-q", "-p", script], cwd=ROOT,
                       capture_output=True, text=True)
    if r.returncode:
        print(r.stdout, r.stderr)
        raise RuntimeError("yosys failed")
    rt = _runtime_dir()
    pic = [] if os.name == "nt" else ["-fPIC"]
    r = subprocess.run([sys.executable, "-m", "ziglang", "c++", "-std=c++14", "-O2", "-shared",
                        *pic, "-I", rt.as_posix(), cc.as_posix(),
                        (rt / "cxxrtl" / "capi" / "cxxrtl_capi.cc").as_posix(),
                        "-o", dll.as_posix()], capture_output=True, text=True)
    if r.returncode:
        print(r.stdout, r.stderr)
        raise RuntimeError("C++ compile failed")
    for junk in (dll.with_suffix(".lib"), dll.with_suffix(".pdb")):
        if junk.exists():
            os.remove(junk)
    return dll


INPUTS = ("clk", "rst", "uart_rx", "uart_cts_n", "cfg_flow", "rx_ready", "tx_data",
          "tx_valid", "baud_set", "baud_value", "baud_reset")
OUTPUTS = ("uart_tx", "uart_rts_n", "rx_data", "rx_valid", "tx_ready", "cur_baud",
           "baud_changed", "baud_err", "err_overrun", "err_frame", "cnt_overrun",
           "cnt_frame", "rx_level", "tx_level")


class LineDriver:
    """The CH343's transmitter: drives uart_rx.

    queue(data, baud, err=0.0)    bytes, 8N1, at baud * (1 + err)
    queue_bits(bits, baud)        raw levels, one per bit time (e.g. a bad stop bit)
    idle(clocks)                  line high for that long
    pulse_low(clocks)             a short low glitch
    If `obey_rts` is set, a byte is only started while rts_n is low.  The caller passes
    rts_n as the CH343 sees it (UartDut delays it by `rts_lag` clocks).
    """

    def __init__(self):
        self.items = []         # (kind, payload)
        self.level = 1
        self.t_next = 0.0       # clock (float) of the next level change
        self.cur = []           # [(level, clocks)] of the item being sent
        self.obey_rts = False
        self.last = 0
        self.sent = 0

    def queue(self, data, baud, err=0.0):
        for b in data:
            self.items.append(("byte", (b, CLK_HZ / (baud * (1 + err)))))

    def queue_bits(self, bits, baud):
        bt = CLK_HZ / baud
        self.items.append(("raw", [(lv, bt) for lv in bits]))

    def idle(self, clocks):
        self.items.append(("raw", [(1, clocks)]))

    def pulse_low(self, clocks):
        self.items.append(("raw", [(0, clocks), (1, 1)]))

    @property
    def busy(self):
        return bool(self.items or self.cur) or self.t_next - self.last > 1

    def tick(self, now, rts_n):
        """Line level for clock `now`."""
        self.last = now
        while now >= self.t_next:
            if self.cur:
                lv, dur = self.cur.pop(0)
                self.level = lv
                self.t_next += dur
                continue
            if not self.items:
                self.level = 1
                self.t_next = now + 1
                break
            kind, p = self.items[0]
            if kind == "byte":
                if self.obey_rts and rts_n:
                    self.level = 1
                    self.t_next = now + 1
                    break
                b, bt = p
                bits = [0] + [(b >> i) & 1 for i in range(8)] + [1]
                self.cur = [(lv, bt) for lv in bits]
                self.sent += 1
            else:
                self.cur = list(p)
            self.items.pop(0)
            self.t_next = max(self.t_next, now)
        return self.level


def decode(edges, baud, end):
    """Bytes in a recorded uart_tx waveform.  edges: [(clock, level)], starting high."""
    bt = CLK_HZ / baud

    def level_at(t):
        lv = 1
        for c, v in edges:
            if c > t:
                break
            lv = v
        return lv

    out, starts = [], []
    i = 0
    t_free = -1
    while i < len(edges):
        c, v = edges[i]
        i += 1
        if v != 0 or c <= t_free:
            continue
        if c + 10 * bt > end:
            break
        bits = [level_at(c + (k + 0.5) * bt) for k in range(10)]
        assert bits[0] == 0 and bits[9] == 1, f"bad frame at clock {c}: {bits}"
        out.append(sum(bits[k + 1] << k for k in range(8)))
        starts.append(c)
        t_free = c + 9.5 * bt
    return bytes(out), starts


class UartDut:
    def __init__(self, params=None):
        lib = ctypes.CDLL(str(build(params)))
        lib.cxxrtl_design_create.restype = ctypes.c_void_p
        lib.cxxrtl_create.restype = ctypes.c_void_p
        lib.cxxrtl_create.argtypes = [ctypes.c_void_p]
        lib.cxxrtl_get_parts.restype = ctypes.POINTER(_Obj)
        lib.cxxrtl_get_parts.argtypes = [ctypes.c_void_p, ctypes.c_char_p,
                                         ctypes.POINTER(ctypes.c_size_t)]
        lib.cxxrtl_step.argtypes = [ctypes.c_void_p]
        self.lib = lib
        self.h = lib.cxxrtl_create(lib.cxxrtl_design_create())
        self.p = {}
        for n in INPUTS + OUTPUTS:
            cnt = ctypes.c_size_t(0)
            o = lib.cxxrtl_get_parts(self.h, n.encode(), ctypes.byref(cnt))
            assert o and cnt.value == 1, n
            self.p[n] = o[0]
        self.nx = {n: o.next for n, o in self.p.items()}
        self.cu = {n: o.curr for n, o in self.p.items()}
        self.now = 0
        self.line = LineDriver()
        self.tx_edges = [(0, 1)]
        self.rts_edges = []
        self.received = bytearray()     # bytes taken from rx_*
        self.to_send = bytearray()      # bytes waiting for tx_*
        self.echo = False               # loop rx_* straight back into tx_*
        self.rx_ready = 1
        self.events = {"baud_changed": 0, "baud_err": 0, "err_overrun": 0, "err_frame": 0}
        self.max_rx_level = 0
        self.rts_seen = [1]
        self.set("uart_cts_n", 0)
        self.set("cfg_flow", 0)
        self.set("rst", 1)
        self.run(4)
        self.set("rst", 0)

    def rts_lag(self, clocks):
        """The CH343 sees rts_n this many clocks late."""
        self.rts_seen = [1] * (clocks + 1)

    def set(self, name, v):
        self.nx[name][0] = v

    def get(self, name):
        return self.cu[name][0]

    def step(self):
        """One clock: inputs for this edge, rising edge, falling edge, then bookkeeping."""
        g, s = self.get, self.set
        self.rts_seen.append(g("uart_rts_n"))
        s("uart_rx", self.line.tick(self.now, self.rts_seen.pop(0)))
        rv, tr = g("rx_valid"), g("tx_ready")
        take = rv and self.rx_ready and (not self.echo or tr)
        s("rx_ready", 1 if take else 0)
        if self.echo:
            s("tx_valid", 1 if take else 0)
            s("tx_data", g("rx_data"))
        else:
            s("tx_valid", 1 if self.to_send else 0)
            if self.to_send:
                s("tx_data", self.to_send[0])
        if take:
            self.received.append(g("rx_data"))
        if not self.echo and self.to_send and tr:
            self.to_send.pop(0)
        s("clk", 1)
        self.lib.cxxrtl_step(self.h)
        s("clk", 0)
        self.lib.cxxrtl_step(self.h)
        s("baud_set", 0)
        s("baud_reset", 0)
        self.now += 1
        tx = g("uart_tx")
        if tx != self.tx_edges[-1][1]:
            self.tx_edges.append((self.now, tx))
        rts = g("uart_rts_n")
        if not self.rts_edges or rts != self.rts_edges[-1][1]:
            self.rts_edges.append((self.now, rts))
        for k in self.events:
            if g(k):
                self.events[k] += 1
        self.max_rx_level = max(self.max_rx_level, g("rx_level"))

    def run(self, clocks):
        for _ in range(int(clocks)):
            self.step()

    def run_until_quiet(self, limit, tail=0, quiet=6000):
        """Run until the line driver is idle, nothing is waiting to be sent, the
        transmitter has finished and uart_tx has not moved for `quiet` clocks (longer than
        a frame at the slowest rate in use), then `tail` clocks more."""
        n = 0
        while n < limit:
            self.step()
            n += 1
            if (not self.line.busy and not self.to_send and self.get("tx_level") == 0
                    and self.now - self.tx_edges[-1][0] > quiet
                    and (not self.get("rx_valid") or not self.rx_ready)):
                break
        self.run(tail)
        assert n < limit, "did not settle"

    def baud(self, value):
        self.set("baud_value", value)
        self.set("baud_set", 1)
        self.run(60)

    def sent_bytes(self, baud):
        return decode(self.tx_edges, baud, self.now)
