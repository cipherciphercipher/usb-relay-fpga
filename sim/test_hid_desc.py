"""hid_desc_fields on its own: mouse field positions from HID report descriptors.

The module is compiled alone with yosys CXXRTL (cached in build/).  Each test feeds it a
report descriptor the way usb_parser does: bytes, then a commit at the end of each good
data packet, or an undo when the packet was bad and is sent again.
"""

import ctypes
import hashlib
import os
import random
import subprocess
import sys
from pathlib import Path

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from build_model import _runtime_dir, _tool, LIB_EXT   # noqa: E402
from kernel import _Obj                                 # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
RTL = ROOT / "rtl" / "hid_desc.v"
BUILD = ROOT / "build"

INPUTS = ("clk", "rst", "clear", "rd_start", "rd_byte", "rd_data", "rd_commit", "rd_undo")
FIELDS = ("desc_m_unsup", "desc_m_id", "desc_m_btn_off", "desc_m_btn_n", "desc_m_x_off",
          "desc_m_x_w", "desc_m_y_off", "desc_m_y_w", "desc_m_wh_off", "desc_m_wh_w",
          "desc_m_pan_ok", "desc_m_pan_off")
KFIELDS = ("desc_k_id", "desc_k_mod_ok", "desc_k_mod_off", "desc_k_keys_off", "desc_k_n_keys",
           "desc_k_bm_off", "desc_k_bm_first", "desc_k_bm_n")
CFIELDS = ("desc_c_known", "desc_c_id", "desc_c_off", "desc_c_16", "desc_c_len")
OUTPUTS = ("desc_valid", "desc_k_valid", "desc_c_valid") + FIELDS + KFIELDS + CFIELDS


def build():
    tag = hashlib.sha256(RTL.read_bytes()).hexdigest()[:16]
    BUILD.mkdir(exist_ok=True)
    dll = BUILD / f"hiddesc_{tag}{LIB_EXT}"
    if dll.exists():
        return dll
    cc = BUILD / f"hiddesc_{tag}.cc"
    rel = lambda p: p.relative_to(ROOT).as_posix()
    script = "; ".join([f"read_verilog -defer {rel(RTL)}", "hierarchy -top hid_desc_fields",
                        "proc", "flatten", "opt_clean", f"write_cxxrtl -O6 {rel(cc)}"])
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


class Dut:
    def __init__(self):
        lib = ctypes.CDLL(str(build()))
        lib.cxxrtl_design_create.restype = ctypes.c_void_p
        lib.cxxrtl_create.restype = ctypes.c_void_p
        lib.cxxrtl_create.argtypes = [ctypes.c_void_p]
        lib.cxxrtl_get_parts.restype = ctypes.POINTER(_Obj)
        lib.cxxrtl_get_parts.argtypes = [ctypes.c_void_p, ctypes.c_char_p,
                                         ctypes.POINTER(ctypes.c_size_t)]
        lib.cxxrtl_step.argtypes = [ctypes.c_void_p]
        self.lib = lib
        self.h = lib.cxxrtl_create(lib.cxxrtl_design_create())
        self.nx, self.cu = {}, {}
        for n in INPUTS + OUTPUTS:
            cnt = ctypes.c_size_t(0)
            o = lib.cxxrtl_get_parts(self.h, n.encode(), ctypes.byref(cnt))
            assert o and cnt.value == 1, n
            self.nx[n], self.cu[n] = o[0].next, o[0].curr
        self.valid = 0                  # desc_valid strobes seen
        self.kvalid = 0                 # desc_k_valid strobes seen
        self.cvalid = 0                 # desc_c_valid strobes seen
        self.clock(rst=1)
        self.clock(rst=1)

    def clock(self, **inputs):
        for n in INPUTS[1:]:
            self.nx[n][0] = inputs.get(n, 0)
        self.nx["clk"][0] = 1
        self.lib.cxxrtl_step(self.h)
        self.nx["clk"][0] = 0
        self.lib.cxxrtl_step(self.h)
        if self.cu["desc_valid"][0]:
            self.valid += 1
        if self.cu["desc_k_valid"][0]:
            self.kvalid += 1
        if self.cu["desc_c_valid"][0]:
            self.cvalid += 1

    def fields(self):
        f = {n[7:]: self.cu[n][0] for n in FIELDS}
        f.update({n[5:]: self.cu[n][0] for n in KFIELDS})
        f.update({n[5:]: self.cu[n][0] for n in CFIELDS})
        return f

    def feed(self, desc, cuts=(), bad=(), gap=0):
        """Send a descriptor.  `cuts` are the byte positions where a packet ends; a packet
        whose number is in `bad` is first sent damaged (cut short, then undone)."""
        self.clock(rd_start=1)
        edges = [0] + sorted(set(c for c in cuts if 0 < c < len(desc))) + [len(desc)]
        for n, (a, b) in enumerate(zip(edges, edges[1:])):
            if n in bad:
                for byte in desc[a:b][: max(1, (b - a) // 2)]:
                    self.clock(rd_byte=1, rd_data=byte ^ 0x5A)
                self.clock(rd_undo=1)
            for byte in desc[a:b]:
                self.clock(rd_byte=1, rd_data=byte)
                for _ in range(gap):
                    self.clock()
            self.clock(rd_commit=1)
        self.clock()
        return self.fields()


@pytest.fixture(scope="module")
def dut():
    return Dut()


def run(desc, **kw):
    d = Dut()
    f = d.feed(bytes(desc), **kw)
    f["k_found"] = int(d.kvalid > 0)
    f["m_found"] = int(d.valid > 0)
    return d.valid > 0 or d.kvalid > 0, f


# ------------------------------------------------------------------ descriptors

# boot-style: 3 buttons + 5 bits padding, X, Y, wheel, 8 bits each
BOOT_WHEEL = [
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x03, 0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x05, 0x81, 0x01,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x03,
    0x81, 0x06, 0xC0, 0xC0,
]

# gaming mouse: 5 buttons + 3 bits padding, 16-bit X and Y, 8-bit wheel, AC Pan
GAMING_16 = [
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x05, 0x15, 0x00, 0x25, 0x01, 0x95, 0x05, 0x75, 0x01, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x16, 0x01, 0x80, 0x26, 0xFF, 0x7F, 0x75, 0x10, 0x95, 0x02,
    0x81, 0x06,
    0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
    0x05, 0x0C, 0x0A, 0x38, 0x02, 0x95, 0x01, 0x81, 0x06,
    0xC0, 0xC0,
]


def with_ids(mouse_id):
    """A keyboard-style consumer report first, then the mouse, each with a report ID; 16
    buttons in two bytes; a vendor Feature report in between that must take no room."""
    return [
        0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, mouse_id + 1,
        0x19, 0x00, 0x2A, 0x3C, 0x02, 0x15, 0x00, 0x26, 0x3C, 0x02, 0x95, 0x01, 0x75, 0x10,
        0x81, 0x00, 0xC0,
        0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x85, mouse_id, 0x09, 0x01, 0xA1, 0x00,
        0x05, 0x09, 0x19, 0x01, 0x29, 0x10, 0x15, 0x00, 0x25, 0x01, 0x95, 0x10, 0x75, 0x01, 0x81, 0x02,
        0x06, 0x00, 0xFF, 0x09, 0x40, 0x95, 0x02, 0x75, 0x08, 0xB1, 0x02,
        0x05, 0x01, 0x16, 0x01, 0x80, 0x26, 0xFF, 0x7F, 0x75, 0x10, 0x95, 0x02,
        0x09, 0x30, 0x09, 0x31, 0x81, 0x06,
        0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x09, 0x38, 0x81, 0x06,
        0xC0, 0xC0,
        # a later report with its own X and Y must not replace the first one
        0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x85, mouse_id + 2,
        0x09, 0x30, 0x09, 0x31, 0x75, 0x08, 0x95, 0x02, 0x81, 0x06, 0xC0,
    ]


# 12-bit X and Y packed into three bytes
PACKED_12 = [
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00, 0x25, 0x01, 0x95, 0x08, 0x75, 0x01, 0x81, 0x02,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x16, 0x01, 0xF8, 0x26, 0xFF, 0x07, 0x75, 0x0C, 0x95, 0x02,
    0x81, 0x06,
    0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
    0xC0, 0xC0,
]

# the same behind a report ID
PACKED_12_ID = PACKED_12[:6] + [0x85, 0x03] + PACKED_12[6:]

# ---- horizontal scroll (Consumer page, AC Pan 0x238)
MOUSE_HEAD = [0x05, 0x01, 0x09, 0x02, 0xA1, 0x01]
BTN_XY_WHEEL = [0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00, 0x25, 0x01, 0x95, 0x08, 0x75, 0x01,
                0x81, 0x02,
                0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x02,
                0x81, 0x06,
                0x09, 0x38, 0x95, 0x01, 0x81, 0x06]
PAN_8 = [0x05, 0x0C, 0x0A, 0x38, 0x02, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06]
# behind a report ID: every byte one later
PAN_ID = MOUSE_HEAD + [0x85, 0x05] + BTN_XY_WHEEL + PAN_8 + [0xC0]
# wheel and pan as two usages of one item, the usage page given inside the usage itself
PAN_SAME_ITEM = MOUSE_HEAD + BTN_XY_WHEEL[:-6] + [
    0x09, 0x38, 0x0B, 0x38, 0x02, 0x0C, 0x00, 0x95, 0x02, 0x81, 0x06, 0xC0]
# 16 bits wide: not handled, the rest of the mouse still is
PAN_16 = MOUSE_HEAD + BTN_XY_WHEEL + [0x05, 0x0C, 0x0A, 0x38, 0x02, 0x16, 0x01, 0x80, 0x26, 0xFF,
                                      0x7F, 0x75, 0x10, 0x95, 0x01, 0x81, 0x06, 0xC0]
# not on a byte: four constant bits in front of it
PAN_OFF_BYTE = MOUSE_HEAD + BTN_XY_WHEEL + [0x75, 0x04, 0x95, 0x01, 0x81, 0x03] + PAN_8 + [0xC0]
# in another report than X and Y, before it and after it
PAN_OTHER_REPORT = (MOUSE_HEAD + [0x85, 0x01] + PAN_8 + [0x85, 0x02] + BTN_XY_WHEEL +
                    [0x85, 0x03] + PAN_8 + [0xC0])
# a constant field with that usage is padding, not a field
PAN_CONSTANT = MOUSE_HEAD + BTN_XY_WHEEL + PAN_8[:-2] + [0x81, 0x03, 0xC0]
# past the part of a report that is handled: byte 64, and byte 128 (where a 7-bit byte
# number would be back at 0)
PAN_AT_64 = MOUSE_HEAD + BTN_XY_WHEEL[:-6] + [
    0x06, 0x00, 0xFF, 0x09, 0x01, 0x75, 0x08, 0x95, 0x3C, 0x81, 0x02,
    0x05, 0x01, 0x09, 0x38, 0x0B, 0x38, 0x02, 0x0C, 0x00, 0x95, 0x02, 0x81, 0x06, 0xC0]
PAN_AT_128 = PAN_AT_64[:PAN_AT_64.index(0x3C)] + [0x7C] + PAN_AT_64[PAN_AT_64.index(0x3C) + 1:]

# ---- a report described in two pieces: its Report ID comes back after another report
BTN_8 = [0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00, 0x25, 0x01, 0x95, 0x08, 0x75, 0x01, 0x81, 0x02]
FEATURE_1 = [0x05, 0x01, 0x09, 0x48, 0x95, 0x01, 0x75, 0x08, 0xB1, 0x02]
XY_12 = [0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x16, 0x01, 0xF8, 0x26, 0xFF, 0x07, 0x75, 0x0C, 0x95, 0x02,
         0x81, 0x06]
XY_8 = [0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x02, 0x81, 0x06]
WHEEL_8 = [0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06]
# buttons, then a Feature report, then the rest of the first report
ID_COMES_BACK = (MOUSE_HEAD + [0x85, 0x01] + BTN_8 + [0x85, 0x02] + FEATURE_1 +
                 [0x85, 0x01] + XY_12 + WHEEL_8 + [0x05, 0x0C, 0x0A, 0x38, 0x02, 0x81, 0x06, 0xC0])
# through two other reports and back
ID_COMES_BACK_LATER = (MOUSE_HEAD + [0x85, 0x01] + BTN_8 + [0x85, 0x02] + FEATURE_1 +
                       [0x85, 0x03] + FEATURE_1 + [0x85, 0x01] + XY_8 + WHEEL_8 + [0xC0])
# the same Report ID given twice in a row
ID_TWICE = MOUSE_HEAD + [0x85, 0x04] + BTN_8 + [0x85, 0x04] + XY_8 + WHEEL_8 + [0xC0]
# buttons, X and Y first, a Feature report, then the wheel of the first report
ID_BACK_FOR_WHEEL = (MOUSE_HEAD + [0x85, 0x1A] + BTN_8 + XY_8 + [0x85, 0x12] + FEATURE_1 +
                     [0x85, 0x1A] + [0x05, 0x01] + WHEEL_8 + [0xC0])


def twelve(buttons, usages, size, count, pad):
    """A mouse with `buttons` one-bit buttons, then the X/Y item, then `pad` constant bits
    and an 8-bit wheel."""
    d = [0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,
         0x05, 0x09, 0x19, 0x01, 0x29, buttons, 0x95, buttons, 0x75, 0x01, 0x81, 0x02,
         0x05, 0x01]
    for u in usages:
        d += [0x09, u]
    d += [0x75, size, 0x95, count, 0x81, 0x06]
    if pad:
        d += [0x75, pad, 0x95, 0x01, 0x81, 0x01]
    d += [0x09, 0x38, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06, 0xC0]
    return d


# shapes that are not the packed pair and must stay refused
PACKED_10 = twelve(8, [0x30, 0x31], 10, 2, 4)           # two 10-bit fields and 4 bits of padding
P12_AT_BIT_4 = twelve(4, [0x30, 0x31], 12, 2, 4)        # X starts four bits into byte 0
P12_Y_FIRST = twelve(8, [0x31, 0x30], 12, 2, 0)         # Y on the byte, X four bits in
P12_PADDED = [                                          # 12 bits each, each padded to 16
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x95, 0x08, 0x75, 0x01, 0x81, 0x02,
    0x05, 0x01, 0x09, 0x30, 0x75, 0x0C, 0x95, 0x01, 0x81, 0x06, 0x75, 0x04, 0x81, 0x01,
    0x09, 0x31, 0x75, 0x0C, 0x81, 0x06, 0x75, 0x04, 0x81, 0x01,
    0x09, 0x38, 0x75, 0x08, 0x81, 0x06, 0xC0,
]

# X..Y given as a usage range, wheel as a 4-byte usage that names its own page, and a
# long item in the middle that has to be skipped
RANGE_AND_LONG = [
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,
    0xFE, 0x03, 0x10, 0x81, 0x02, 0x75,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x95, 0x08, 0x75, 0x01, 0x81, 0x02,
    0x05, 0x01, 0x19, 0x30, 0x29, 0x31, 0x75, 0x08, 0x95, 0x02, 0x81, 0x06,
    0x05, 0x0C, 0x0B, 0x38, 0x00, 0x01, 0x00, 0x95, 0x01, 0x81, 0x06,
    0xC0,
]

JOYSTICK = [
    0x05, 0x01, 0x09, 0x04, 0xA1, 0x01, 0x09, 0x01, 0xA1, 0x00,
    0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x02, 0x81, 0x02,
    0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x95, 0x08, 0x75, 0x01, 0x81, 0x02, 0xC0, 0xC0,
]

KEYBOARD = [
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01, 0x75, 0x08, 0x81, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0xC0,
]

# NKRO: modifier byte, then one bit per key for usages 0x04..0x73 (14 bytes)
NKRO = [
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x05, 0x08, 0x19, 0x01, 0x29, 0x05, 0x95, 0x05, 0x75, 0x01, 0x91, 0x02,
    0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x05, 0x07, 0x19, 0x04, 0x29, 0x73, 0x95, 0x70, 0x75, 0x01, 0x81, 0x02,
    0xC0,
]

# NKRO behind a report ID, with a 6-key array in the same report in front of the bitmap,
# after a consumer-control report that has to be ignored
NKRO_HYBRID_ID = [
    0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01, 0x85, 0x02,
    0x19, 0x00, 0x2A, 0x3C, 0x02, 0x15, 0x00, 0x26, 0x3C, 0x02, 0x95, 0x01, 0x75, 0x10, 0x81, 0x00,
    0xC0,
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x06,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x19, 0x00, 0x29, 0x65, 0x81, 0x00,
    0x19, 0x00, 0x29, 0x9F, 0x15, 0x00, 0x25, 0x01, 0x95, 0xA0, 0x75, 0x01, 0x81, 0x02,
    0xC0,
]

# bitmap that starts in the middle of a byte: cannot be used
NKRO_MISALIGNED = [
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
    0x95, 0x01, 0x75, 0x04, 0x81, 0x01,
    0x19, 0x04, 0x29, 0x6B, 0x95, 0x68, 0x75, 0x01, 0x81, 0x02,
    0xC0,
]

CASES = {
    "boot_keyboard": (KEYBOARD, dict(m_found=0, k_found=1, k_id=0, k_mod_ok=1, k_mod_off=0,
                                     k_keys_off=2, k_n_keys=6, k_bm_n=0)),
    "nkro": (NKRO, dict(m_found=0, k_found=1, k_id=0, k_mod_ok=1, k_mod_off=0, k_n_keys=0,
                        k_bm_off=1, k_bm_first=0x04, k_bm_n=0x70)),
    "nkro_hybrid_id": (NKRO_HYBRID_ID, dict(m_found=0, k_found=1, k_id=6, k_mod_ok=1, k_mod_off=1,
                                            k_keys_off=2, k_n_keys=6, k_bm_off=8,
                                            k_bm_first=0x00, k_bm_n=0xA0)),
    "nkro_misaligned": (NKRO_MISALIGNED, dict(k_found=1, k_mod_ok=1, k_mod_off=0, k_n_keys=0,
                                              k_bm_n=0)),
    "boot_wheel": (BOOT_WHEEL, dict(unsup=0, id=0, btn_off=0, btn_n=3, x_off=1, x_w=8,
                                    y_off=2, y_w=8, wh_off=3, wh_w=8, pan_ok=0)),
    "gaming_16": (GAMING_16, dict(unsup=0, id=0, btn_off=0, btn_n=5, x_off=1, x_w=16,
                                  y_off=3, y_w=16, wh_off=5, wh_w=8, pan_ok=1, pan_off=6)),
    "report_ids": (with_ids(2), dict(unsup=0, id=2, btn_off=1, btn_n=16, x_off=3, x_w=16,
                                     y_off=5, y_w=16, wh_off=7, wh_w=8, pan_ok=0)),
    "packed_12": (PACKED_12, dict(unsup=0, id=0, btn_off=0, btn_n=8, x_off=1, x_w=12,
                                  y_off=2, y_w=12, wh_off=4, wh_w=8, pan_ok=0)),
    "pan_id": (PAN_ID, dict(unsup=0, id=5, btn_off=1, x_off=2, x_w=8, y_off=3, y_w=8,
                            wh_off=4, wh_w=8, pan_ok=1, pan_off=5)),
    "pan_same_item": (PAN_SAME_ITEM, dict(unsup=0, id=0, x_off=1, y_off=2, wh_off=3, wh_w=8,
                                          pan_ok=1, pan_off=4)),
    "pan_16": (PAN_16, dict(unsup=0, x_off=1, x_w=8, y_off=2, wh_off=3, wh_w=8, pan_ok=0)),
    "pan_off_byte": (PAN_OFF_BYTE, dict(unsup=0, x_off=1, x_w=8, wh_off=3, wh_w=8, pan_ok=0)),
    "pan_other_report": (PAN_OTHER_REPORT, dict(unsup=0, id=2, btn_off=1, x_off=2, x_w=8,
                                                y_off=3, wh_off=4, wh_w=8, pan_ok=0)),
    "pan_constant": (PAN_CONSTANT, dict(unsup=0, x_off=1, x_w=8, wh_off=3, wh_w=8, pan_ok=0)),
    "pan_at_64": (PAN_AT_64, dict(unsup=0, x_off=1, x_w=8, y_off=2, wh_off=63, wh_w=8, pan_ok=0)),
    "pan_at_128": (PAN_AT_128, dict(unsup=0, x_off=1, x_w=8, y_off=2, wh_w=0, pan_ok=0)),
    # the fields found after the ID came back are where they really are; what was found
    # before it (the buttons) is not kept
    "id_comes_back": (ID_COMES_BACK, dict(unsup=0, id=1, btn_n=0, x_off=2, x_w=12, y_off=3,
                                          y_w=12, wh_off=5, wh_w=8, pan_ok=1, pan_off=6)),
    "id_comes_back_later": (ID_COMES_BACK_LATER, dict(unsup=0, id=1, btn_n=0, x_off=2, x_w=8,
                                                      y_off=3, y_w=8, wh_off=4, wh_w=8)),
    "id_twice": (ID_TWICE, dict(unsup=0, id=4, btn_off=1, btn_n=8, x_off=2, x_w=8, y_off=3,
                                y_w=8, wh_off=4, wh_w=8)),
    # X and Y are complete before the other report: what comes after is not looked at
    "id_back_for_wheel": (ID_BACK_FOR_WHEEL, dict(unsup=0, id=0x1A, btn_off=1, btn_n=8, x_off=2,
                                                  x_w=8, y_off=3, y_w=8, wh_w=0, pan_ok=0)),
    "packed_12_id": (PACKED_12_ID, dict(unsup=0, id=3, btn_off=1, btn_n=8, x_off=2, x_w=12,
                                        y_off=3, y_w=12, wh_off=5, wh_w=8)),
    "packed_10": (PACKED_10, dict(unsup=1, id=0, btn_off=0, btn_n=8, x_w=0, y_w=0,
                                  wh_off=4, wh_w=8)),
    "p12_at_bit_4": (P12_AT_BIT_4, dict(unsup=1, id=0, btn_off=0, btn_n=4, x_w=0, y_w=0,
                                        wh_off=4, wh_w=8)),
    "p12_y_first": (P12_Y_FIRST, dict(unsup=1, id=0, btn_off=0, btn_n=8, x_w=0, y_w=0,
                                      wh_off=4, wh_w=8)),
    "p12_padded": (P12_PADDED, dict(unsup=1, id=0, btn_off=0, btn_n=8, x_w=0, y_w=0,
                                    wh_off=5, wh_w=8)),
    "range_and_long": (RANGE_AND_LONG, dict(unsup=0, id=0, btn_off=0, btn_n=8, x_off=1, x_w=8,
                                            y_off=2, y_w=8, wh_off=3, wh_w=8)),
}


def check(got, want, what):
    for k, v in want.items():
        assert got[k] == v, f"{what}: {k} is {got[k]}, expected {v}"


@pytest.mark.parametrize("name", list(CASES))
def test_fields(name):
    desc, want = CASES[name]
    ok, got = run(desc)
    assert ok, f"{name}: no result"
    check(got, want, name)


def test_not_a_mouse_or_keyboard():
    ok, _ = run(JOYSTICK)
    assert not ok, "took fields from a joystick"
    for name in ("boot_wheel", "gaming_16", "report_ids", "packed_12", "packed_12_id",
                 "packed_10", "range_and_long"):
        _, f = run(CASES[name][0])
        assert f["m_found"] and not f["k_found"], name


@pytest.mark.parametrize("name", list(CASES))
def test_any_packet_split(name):
    """The result does not depend on where the packets end: every single cut, then
    8-byte packets (low speed) and 64-byte packets."""
    desc, want = CASES[name]
    desc = bytes(desc)
    for cut in range(1, len(desc)):
        ok, got = run(desc, cuts=[cut])
        assert ok
        check(got, want, f"{name} cut at {cut}")
    for mps in (8, 64):
        ok, got = run(desc, cuts=range(mps, len(desc), mps), gap=2)
        assert ok
        check(got, want, f"{name} in {mps}-byte packets")


@pytest.mark.parametrize("name", list(CASES))
def test_damaged_packets_are_undone(name):
    """Any packet sent damaged first, then again: same result as a clean transfer."""
    desc, want = CASES[name]
    desc = bytes(desc)
    rng = random.Random(len(desc))
    cuts = list(range(8, len(desc), 8))
    for bad in range(len(cuts) + 1):
        ok, got = run(desc, cuts=cuts, bad=[bad])
        assert ok
        check(got, want, f"{name} packet {bad} damaged")
    for _ in range(40):
        cuts = sorted(rng.sample(range(1, len(desc)), 6))
        bad = rng.sample(range(7), 3)
        ok, got = run(desc, cuts=cuts, bad=bad)
        assert ok
        check(got, want, f"{name} cuts {cuts} bad {bad}")


def test_new_descriptor_replaces_the_old():
    d = Dut()
    check(d.feed(bytes(GAMING_16)), CASES["gaming_16"][1], "first")
    n = d.valid
    d.feed(bytes(KEYBOARD))                     # another interface: nothing new
    assert d.valid == n
    check(d.fields(), CASES["gaming_16"][1], "kept")
    check(d.feed(bytes(BOOT_WHEEL)), CASES["boot_wheel"][1], "second")
    d.clock(clear=1)
    d.clock()
    assert d.fields()["x_w"] == 0


def test_wheel_in_a_later_packet():
    """X and Y are reported as soon as their packet is good; the wheel follows."""
    desc = bytes(GAMING_16)
    cut = desc.index(bytes([0x09, 0x38]))
    d = Dut()
    d.clock(rd_start=1)
    for byte in desc[:cut]:
        d.clock(rd_byte=1, rd_data=byte)
    d.clock(rd_commit=1)
    d.clock()
    assert d.valid == 1 and d.fields()["x_w"] == 16 and d.fields()["wh_w"] == 0
    for byte in desc[cut:]:
        d.clock(rd_byte=1, rd_data=byte)
    d.clock(rd_commit=1)
    d.clock()
    check(d.fields(), CASES["gaming_16"][1], "after the wheel")


# ------------------------------------------------------------------ consumer (media keys)

def _cons(rid=0, umin=0, umax=0xE9, lmin=0, size=8, count=1, variable=False, named=False,
          page_pad=False):
    """A Consumer Control collection holding one usage field.  named=True lists usages
    one by one (no Usage Minimum); variable=True makes it a bitmap, not an array."""
    d = [0x05, 0x0C, 0x09, 0x01, 0xA1, 0x01]        # Usage Page Consumer, Usage Consumer Control, Collection App
    if rid:
        d += [0x85, rid]
    if named:
        d += [0x09, 0xE9, 0x09, 0xEA, 0x09, 0xCD]   # Volume Up / Down / Play-Pause, by name
    else:
        d += [0x19, umin & 0xFF]                    # Usage Minimum
        if umax > 0xFF:
            d += [0x2A, umax & 0xFF, (umax >> 8) & 0xFF]
        else:
            d += [0x29, umax & 0xFF]                # Usage Maximum
    d += [0x15, lmin & 0xFF]                        # Logical Minimum
    if umax > 0xFF:
        d += [0x26, umax & 0xFF, (umax >> 8) & 0xFF]
    else:
        d += [0x25, umax & 0xFF]                    # Logical Maximum
    d += [0x95, count, 0x75, size, 0x81, 0x02 if variable else 0x00, 0xC0]
    return d


def crun(desc, **kw):
    d = Dut()
    f = d.feed(bytes(desc), **kw)
    f["c_found"] = int(d.cvalid > 0)
    return f


def test_consumer_16bit_array_no_id():
    f = crun(_cons(rid=0, umax=0x023C, size=16))
    assert f["c_found"] == 1 and f["c_known"] == 1
    assert f["c_id"] == 0 and f["c_off"] == 0 and f["c_16"] == 1 and f["c_len"] == 2


def test_consumer_8bit_array_with_id():
    f = crun(_cons(rid=3, umax=0xE9, size=8))
    assert f["c_found"] == 1 and f["c_known"] == 1
    assert f["c_id"] == 3 and f["c_off"] == 1 and f["c_16"] == 0 and f["c_len"] == 2


def test_consumer_logical_min_one_is_accepted():
    f = crun(_cons(rid=4, umin=1, lmin=1, umax=0xE9, size=8))
    assert f["c_found"] == 1 and f["c_off"] == 1 and f["c_len"] == 2


def test_consumer_logical_min_zero_usage_min_one_is_refused():
    f = crun(_cons(rid=5, umin=1, lmin=0, umax=0xE9, size=8))
    assert f["c_found"] == 0 and f["c_known"] == 0


def test_consumer_report_over_16_bytes_has_length_zero():
    f = crun(_cons(rid=6, umax=0xE9, size=8, count=17))
    assert f["c_found"] == 1 and f["c_known"] == 1 and f["c_len"] == 0


def test_consumer_bitmap_is_refused():
    f = crun(_cons(rid=7, umin=1, umax=0x08, size=1, count=8, variable=True))
    assert f["c_found"] == 0 and f["c_known"] == 0


def test_consumer_named_usage_array_is_refused():
    f = crun(_cons(rid=8, named=True, size=8))
    assert f["c_found"] == 0 and f["c_known"] == 0


def test_consumer_in_with_ids_descriptor():
    # with_ids() begins with a 16-bit consumer array (id = mouse_id + 1) before the mouse
    f = crun(with_ids(0x10))
    assert f["c_found"] == 1 and f["c_known"] == 1
    assert f["c_id"] == 0x11 and f["c_off"] == 1 and f["c_16"] == 1 and f["c_len"] == 3


def test_consumer_result_survives_a_later_keyboard_only_descriptor():
    d = Dut()
    d.feed(bytes(_cons(rid=3, umax=0xE9, size=8)))
    assert d.cvalid == 1 and d.fields()["c_known"] == 1 and d.fields()["c_id"] == 3
    d.feed(bytes(BOOT_WHEEL))                        # a plain mouse, no consumer collection
    f = d.fields()
    assert f["c_known"] == 1 and f["c_id"] == 3 and f["c_len"] == 2   # consumer result left alone
