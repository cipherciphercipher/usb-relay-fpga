"""One RTL module on its own: compile it with yosys CXXRTL (cached in build/, keyed on the
sources) and clock it from Python.  For unit tests of modules that are not in the relay
core's model yet."""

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
BUILD = ROOT / "build"


def build(top, files):
    files = [ROOT / f for f in files]
    h = hashlib.sha256(top.encode())
    for f in files:
        h.update(f.read_bytes())
    tag = h.hexdigest()[:16]
    BUILD.mkdir(exist_ok=True)
    dll = BUILD / f"unit_{top}_{tag}{LIB_EXT}"
    if dll.exists():
        return dll
    cc = BUILD / f"unit_{top}_{tag}.cc"
    rel = lambda p: p.relative_to(ROOT).as_posix()
    script = "; ".join([f"read_verilog -defer {rel(f)}" for f in files]
                       + [f"hierarchy -top {top}", "proc", "flatten", "opt_clean",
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


class Unit:
    """`inputs` keep their value until set again; `strobes` go back to 0 after each clock."""

    def __init__(self, top, files, inputs, strobes, outputs):
        lib = ctypes.CDLL(str(build(top, files)))
        lib.cxxrtl_design_create.restype = ctypes.c_void_p
        lib.cxxrtl_create.restype = ctypes.c_void_p
        lib.cxxrtl_create.argtypes = [ctypes.c_void_p]
        lib.cxxrtl_get_parts.restype = ctypes.POINTER(_Obj)
        lib.cxxrtl_get_parts.argtypes = [ctypes.c_void_p, ctypes.c_char_p,
                                         ctypes.POINTER(ctypes.c_size_t)]
        lib.cxxrtl_step.argtypes = [ctypes.c_void_p]
        self.lib = lib
        self.h = lib.cxxrtl_create(lib.cxxrtl_design_create())
        self.o = {}
        for n in ("clk",) + tuple(inputs) + tuple(strobes) + tuple(outputs):
            cnt = ctypes.c_size_t(0)
            o = lib.cxxrtl_get_parts(self.h, n.encode(), ctypes.byref(cnt))
            assert o and cnt.value == 1, n
            self.o[n] = o[0]
        self.strobes = tuple(strobes)

    def set(self, name, v):
        o = self.o[name]
        for i in range((o.width + 31) // 32):
            o.next[i] = (v >> (32 * i)) & 0xFFFFFFFF

    def get(self, name):
        o = self.o[name]
        return sum(o.curr[i] << (32 * i) for i in range((o.width + 31) // 32))

    def settle(self, **strobes):
        """Apply the inputs without a clock edge, to read combinational outputs."""
        for n in self.strobes:
            self.set(n, strobes.get(n, 0))
        self.lib.cxxrtl_step(self.h)

    def clock(self, **strobes):
        for n in self.strobes:
            self.set(n, strobes.get(n, 0))
        self.set("clk", 1)
        self.lib.cxxrtl_step(self.h)
        self.set("clk", 0)
        self.lib.cxxrtl_step(self.h)
