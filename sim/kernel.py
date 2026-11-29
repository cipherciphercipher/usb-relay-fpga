"""Simulation kernel.

Time is an integer number of picoseconds.  Everything outside the FPGA (PHYs, USB wires,
host, mouse) is event driven and may act at any picosecond.  The FPGA design is a compiled
model that is stepped once per fast-clock edge; whatever the outside world did before an
edge is what the design samples at that edge.
"""

import ctypes
import heapq

FAST_MULT = 4
TFAST = 4167                    # ps: one period of the 240 MHz sampling clock
T60 = TFAST * FAST_MULT         # ps: one period of the 60 MHz ULPI clock


class Event:
    """Something a process can wait for."""
    __slots__ = ("_waiters",)

    def __init__(self):
        self._waiters = []

    def fire(self, value=None):
        if self._waiters:
            ws, self._waiters = self._waiters, []
            for w in ws:
                w(self, value)


class Proc:
    """A generator-based process.

    The generator may yield
        int                      sleep that many picoseconds
        Event                    wait for it; the yield returns the fired value
        (events, timeout_ps)     wait for the first of several events or the timeout;
                                 the yield returns (event, value) or (None, None)
    """

    def __init__(self, sim, gen, name=""):
        self.sim = sim
        self.gen = gen
        self.name = name
        self.done = False
        self.result = None
        self.finished = Event()
        self._tok = 0

    def _resume(self, value):
        try:
            req = self.gen.send(value)
        except StopIteration as e:
            self.done = True
            self.result = e.value
            self.finished.fire(e.value)
            return
        self._tok += 1
        tok = self._tok
        if isinstance(req, int):
            self.sim.at(self.sim.now + max(req, 0), self._wake, tok, None)
        elif isinstance(req, Event):
            req._waiters.append(lambda ev, v: self._wake(tok, v))
        else:
            events, timeout = req
            for ev in events:
                ev._waiters.append(lambda ev, v: self._wake(tok, (ev, v)))
            if timeout is not None:
                self.sim.at(self.sim.now + max(timeout, 0), self._wake, tok, (None, None))

    def _wake(self, tok, value):
        if tok != self._tok or self.done:
            return
        self._tok += 1
        self._resume(value)


class _Obj(ctypes.Structure):
    _fields_ = [("type", ctypes.c_uint32), ("flags", ctypes.c_uint32),
                ("width", ctypes.c_size_t), ("lsb_at", ctypes.c_size_t),
                ("depth", ctypes.c_size_t), ("zero_at", ctypes.c_size_t),
                ("curr", ctypes.POINTER(ctypes.c_uint32)),
                ("next", ctypes.POINTER(ctypes.c_uint32)),
                ("outline", ctypes.c_void_p), ("attrs", ctypes.c_void_p)]


class Dut:
    """The compiled relay core (tb_wrap)."""

    def __init__(self, dll_path):
        lib = ctypes.CDLL(str(dll_path))
        lib.cxxrtl_design_create.restype = ctypes.c_void_p
        lib.cxxrtl_create.restype = ctypes.c_void_p
        lib.cxxrtl_create.argtypes = [ctypes.c_void_p]
        lib.cxxrtl_get_parts.restype = ctypes.POINTER(_Obj)
        lib.cxxrtl_get_parts.argtypes = [ctypes.c_void_p, ctypes.c_char_p,
                                         ctypes.POINTER(ctypes.c_size_t)]
        lib.cxxrtl_step.argtypes = [ctypes.c_void_p]
        lib.cxxrtl_step.restype = ctypes.c_size_t
        self.lib = lib
        self.h = lib.cxxrtl_create(lib.cxxrtl_design_create())
        self.clk60 = self.obj("clk60")
        self.clk_fast = self.obj("clk_fast")
        self.rst = self.obj("rst")
        self.pins_in = self.obj("pins_in")
        self.pins_out = self.obj("pins_out")

    def obj(self, name):
        n = ctypes.c_size_t(0)
        p = self.lib.cxxrtl_get_parts(self.h, name.encode(), ctypes.byref(n))
        if not p or n.value != 1:
            raise KeyError(name)
        return p[0]

    def peek(self, name):
        o = self.obj(name)
        v = 0
        for i in range((o.width + 31) // 32):
            v |= o.curr[i] << (32 * i)
        return v


class Sim:
    def __init__(self, dut=None):
        self.now = 0
        self._q = []
        self._seq = 0
        self._edge = 0
        self._stop = False
        self.dut = dut
        self.pins_in = 0
        self.pins_in_dirty = True
        self.pins_out = 0
        self.clk60_fns = []         # called at every 60 MHz rising edge
        self.out_fns = []           # called with (new, old) when the design's outputs change
        self.cycles = 0

    # ---- scheduling -------------------------------------------------------------
    def at(self, t, fn, *args):
        heapq.heappush(self._q, (t, self._seq, fn, args))
        self._seq += 1

    def after(self, dt, fn, *args):
        self.at(self.now + dt, fn, *args)

    def spawn(self, gen, name=""):
        p = Proc(self, gen, name)
        self.at(self.now, p._resume, None)
        return p

    def stop(self):
        self._stop = True

    def set_in(self, shift, width, value):
        mask = ((1 << width) - 1) << shift
        v = (self.pins_in & ~mask) | ((value << shift) & mask)
        if v != self.pins_in:
            self.pins_in = v
            self.pins_in_dirty = True

    # ---- running ----------------------------------------------------------------
    def run(self, duration, until=None):
        """Advance by `duration` ps, or until the process `until` finishes."""
        end = self.now + duration
        self._stop = False
        if until is not None:
            if until.done:
                return True
            until.finished._waiters.append(lambda ev, v: self.stop())
        if self.dut is None:
            self._run_events(end)
        else:
            self._run_dut(end)
        return until.done if until is not None else True

    def _run_events(self, end):
        q = self._q
        pop = heapq.heappop
        while q and q[0][0] <= end and not self._stop:
            t, _, fn, args = pop(q)
            self.now = t
            fn(*args)
        if not self._stop:
            self.now = end

    def _run_dut(self, end):
        q = self._q
        pop = heapq.heappop
        dut = self.dut
        step = dut.lib.cxxrtl_step
        h = dut.h
        clk60 = dut.clk60.next
        clkf = dut.clk_fast.next
        pin = dut.pins_in.next
        pout = dut.pins_out.curr
        edge = self._edge
        clk60_fns = self.clk60_fns
        out_fns = self.out_fns
        while True:
            t_edge = edge * TFAST
            while q and q[0][0] <= t_edge:
                t, _, fn, args = pop(q)
                self.now = t
                fn(*args)
            if t_edge > end or self._stop:
                break
            self.now = t_edge
            if self.pins_in_dirty:
                pin[0] = self.pins_in
                self.pins_in_dirty = False
            ph = edge & 3
            if ph == 0:
                clk60[0] = 1
            elif ph == 2:
                clk60[0] = 0
            clkf[0] = 1
            step(h)
            if ph == 0:
                for fn in clk60_fns:
                    fn()
                if self.pins_in_dirty:
                    pin[0] = self.pins_in
                    self.pins_in_dirty = False
            clkf[0] = 0
            step(h)
            out = pout[0] | (pout[1] << 32)
            if out != self.pins_out:
                old = self.pins_out
                self.pins_out = out
                for fn in out_fns:
                    fn(out, old)
            edge += 1
        self.cycles += edge - self._edge
        self._edge = edge
        if not self._stop and self.now < end:
            self.now = end

    def reset_dut(self, cycles=8):
        self.dut.rst.next[0] = 1
        self.run(cycles * T60)
        self.dut.rst.next[0] = 0
