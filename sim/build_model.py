"""Build the simulation model of the relay core.

Verilog --(yosys write_cxxrtl)--> C++ --(zig c++)--> DLL, loaded by dut.py through ctypes.
The result is cached in build/ and keyed on the RTL contents and the parameters.
"""

import hashlib
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RTL = [ROOT / "rtl" / n for n in ("ulpi_port.v", "fsls_repeater.v", "fsls_add.v","hs_channel.v", "relay_ctrl.v", "usb_parser.v", "hid_desc.v", "hid_add_input.v", "hid_hold.v",
                              "usb_relay_core.v")]
TB = ROOT / "sim" / "tb_wrap.v"
BUILD = ROOT / "build"


LIB_EXT = ".dll" if os.name == "nt" else (".dylib" if sys.platform == "darwin" else ".so")


def _tool(name):
    """A YoWASP tool installed next to the running Python, or on the PATH."""
    exe = Path(sys.executable).parent / (name + (".exe" if os.name == "nt" else ""))
    return str(exe) if exe.exists() else (shutil.which(name) or name)


def _runtime_dir():
    import yowasp_yosys
    return Path(yowasp_yosys.__file__).parent / "share" / "include" / "backends" / "cxxrtl" / "runtime"


def build(params=None, verbose=False):
    """Return the path of a DLL for tb_wrap with the given parameter overrides."""
    params = dict(params or {})
    h = hashlib.sha256()
    for f in RTL + [TB]:
        h.update(f.read_bytes())
    h.update(repr(sorted(params.items())).encode())
    tag = h.hexdigest()[:16]
    BUILD.mkdir(exist_ok=True)
    dll = BUILD / f"relay_{tag}{LIB_EXT}"
    if dll.exists():
        return dll

    cc = BUILD / f"relay_{tag}.cc"
    rel = lambda p: p.relative_to(ROOT).as_posix()      # yosys runs sandboxed in ROOT
    script = "; ".join(
        [f"read_verilog -defer {rel(f)}" for f in RTL + [TB]]
        + [f"chparam -set {k} {v} tb_wrap" for k, v in sorted(params.items())]
        + ["hierarchy -top tb_wrap", "proc", "flatten", "opt_clean",
           f"write_cxxrtl -O6 {rel(cc)}"]
    )
    r = subprocess.run([_tool("yowasp-yosys"), "-q", "-p", script], cwd=ROOT,
                       capture_output=True, text=True)
    if verbose or r.returncode:
        print(r.stdout, r.stderr)
    if r.returncode:
        raise RuntimeError("yosys failed")

    rt = _runtime_dir()
    pic = [] if os.name == "nt" else ["-fPIC"]
    cmd = [sys.executable, "-m", "ziglang", "c++", "-std=c++14", "-O2", "-shared", *pic,
           "-I", rt.as_posix(), cc.as_posix(),
           (rt / "cxxrtl" / "capi" / "cxxrtl_capi.cc").as_posix(),
           "-o", dll.as_posix()]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        print(r.stdout, r.stderr)
        raise RuntimeError("C++ compile failed")
    for junk in (dll.with_suffix(".lib"), dll.with_suffix(".pdb")):
        if junk.exists():
            os.remove(junk)
    return dll


if __name__ == "__main__":
    print(build(verbose=True))
