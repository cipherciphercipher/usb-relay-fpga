"""Simulated USB devices: what a device *is*.

UsbFunction   descriptors, control endpoint, IN endpoints with queued reports, data
              toggles.  Knows nothing about wires or speed; usbdevice.UsbDevice puts
              one on a wire pair.
"""

import struct
from collections import deque

import usbcodec as uc

# ---- descriptor helpers -------------------------------------------------------------

MOUSE_REPORT_DESC = bytes.fromhex(
    "05010902a1010901a100050919012905150025019505750181029501750381010501"
    "0930093116018026ff7f75109502810609381581257f750895018106c0c0")

KBD_REPORT_DESC = bytes.fromhex(
    "05010906a101050719e029e715002501750195088102950175088101950575010508"
    "19012905910295017503910195067508150025650507190029658100c0")


def string_desc(s):
    b = s.encode("utf-16-le")
    return bytes([len(b) + 2, 3]) + b


def device_desc(bcd_usb=0x0200, mps0=8, vid=0x1209, pid=0x0001, bcd_dev=0x0100,
                dev_class=0, n_cfg=1, serial=0):
    return struct.pack("<BBHBBBBHHHBBBB", 18, 1, bcd_usb, dev_class, 0, 0, mps0,
                       vid, pid, bcd_dev, 1, 2, serial, n_cfg)


def hid_interface(num, ep_addr, report_len, protocol, mps=8, interval=1, boot=1):
    iface = struct.pack("<BBBBBBBBB", 9, 4, num, 0, 1, 3, boot, protocol, 0)
    hid = struct.pack("<BBHBBBH", 9, 0x21, 0x0111, 0, 1, 0x22, report_len)
    ep = struct.pack("<BBBBHB", 7, 5, ep_addr, 3, mps, interval)
    return iface + hid + ep


def config_desc(interfaces, attrs=0xA0, max_power=50):
    body = b"".join(interfaces)
    return struct.pack("<BBHBBBBB", 9, 2, 9 + len(body), len(interfaces), 1, 0, attrs, max_power) + body


class UsbFunction:
    """Logical USB device: control endpoint 0 plus interrupt IN endpoints."""

    def __init__(self, name, dev_desc, cfg_desc, strings=("Sim", "Device"), hid_reports=None,
                 qualifier=None, other_speed_cfg=None):
        self.name = name
        self.dev_desc = dev_desc
        self.cfg_desc = cfg_desc
        self.strings = [bytes([4, 3, 9, 4])] + [string_desc(s) for s in strings]
        self.hid_reports = dict(hid_reports or {})      # interface -> report descriptor
        self.qualifier = qualifier
        self.other_speed_cfg = other_speed_cfg
        self.mps0 = dev_desc[7]
        self.ctrl_naks = 0          # NAK this many IN tokens before each control data stage
        self.int_naks = 0           # NAK this many polls before each queued report
        self.stall_ep = set()
        self.nyet_out = False       # high speed: answer accepted OUT data with NYET
        self.out_received = b""
        self.in_q = {}
        self.in_toggle = {}
        self.delivered = {}
        self.stats = dict(nak=0, stall=0, data=0, ack=0, setup=0, retry=0)
        self.bus_reset()
        self.resets = 0

    # ---- state ------------------------------------------------------------------
    def bus_reset(self, count=True):
        self.addr = 0
        self.configured = 0
        self.stage = None
        self.pending_addr = None
        if count:
            self.resets = getattr(self, "resets", 0) + 1
        for ep in self.in_toggle:
            self.in_toggle[ep] = 0

    def add_in_ep(self, ep):
        self.in_q[ep] = deque()
        self.in_toggle[ep] = 0
        self.delivered[ep] = []
        self._int_nak_left = {}

    def queue(self, ep, report):
        self.in_q[ep].append(bytes(report))

    # ---- endpoint 0 -------------------------------------------------------------
    def handle_setup(self, setup):
        self.stats["setup"] += 1
        bm, req, val, idx, length = struct.unpack("<BBHHH", setup)
        self.stage = None
        self.pending_addr = None
        data = None
        ok = False
        if bm & 0x80:
            data = self.get_data(bm, req, val, idx, length)
            if data is not None:
                self.ep0_data = data[:length]
                self.ep0_off = 0
                self.ep0_toggle = 1
                self.ep0_len = length
                self.ep0_nak = self.ctrl_naks
                self.stage = "in"
                ok = True
        else:
            ok = self.set_request(bm, req, val, idx, length)
            if ok:
                self.ep0_nak = self.ctrl_naks
                self.stage = "out" if length else "status_in"
                self.ep0_out = b""
                self.ep0_len = length
        if not ok:
            self.stage = "stall"

    def get_data(self, bm, req, val, idx, length):
        if bm == 0x80 and req == 6:                 # GET_DESCRIPTOR
            t, i = val >> 8, val & 0xFF
            if t == 1:
                return self.dev_desc
            if t == 2:
                return self.cfg_desc
            if t == 3 and i < len(self.strings):
                return self.strings[i]
            if t == 6:
                return self.qualifier
            if t == 7:
                return self.other_speed_cfg
            return None
        if bm == 0x81 and req == 6:                 # interface: HID report descriptor
            if val >> 8 == 0x22 and idx in self.hid_reports:
                return self.hid_reports[idx]
            return None
        if bm == 0x80 and req == 0:                 # GET_STATUS
            return b"\x00\x00"
        if bm == 0x80 and req == 8:                 # GET_CONFIGURATION
            return bytes([self.configured])
        return None

    def set_request(self, bm, req, val, idx, length):
        if bm == 0x00 and req == 5:                 # SET_ADDRESS
            self.pending_addr = val & 0x7F
            return True
        if bm == 0x00 and req == 9:                 # SET_CONFIGURATION
            self.configured = val & 0xFF
            for ep in self.in_toggle:
                self.in_toggle[ep] = 0
            return True
        if bm == 0x21 and req in (0x0A, 0x0B, 0x09):  # HID SET_IDLE / SET_PROTOCOL / SET_REPORT
            return True
        if bm in (0x00, 0x01, 0x02) and req in (1, 3, 11):   # CLEAR/SET_FEATURE, SET_INTERFACE
            return True
        return False

    # ---- token handling ---------------------------------------------------------
    def in_token(self, ep):
        """Returns ('data', pid, payload), 'nak', 'stall' or None (stay silent)."""
        if ep == 0:
            if self.stage == "stall":
                self.stats["stall"] += 1
                return "stall"
            if self.stage == "in":
                if self.ep0_nak > 0:
                    self.ep0_nak -= 1
                    self.stats["nak"] += 1
                    return "nak"
                chunk = self.ep0_data[self.ep0_off:self.ep0_off + self.mps0]
                return ("data", uc.DATA1 if self.ep0_toggle else uc.DATA0, chunk)
            if self.stage == "status_in":
                if self.ep0_nak > 0:
                    self.ep0_nak -= 1
                    self.stats["nak"] += 1
                    return "nak"
                return ("data", uc.DATA1, b"")
            self.stats["nak"] += 1
            return "nak"
        if ep in self.in_q and self.configured:
            if ep in self.stall_ep:
                self.stats["stall"] += 1
                return "stall"
            if self.in_q[ep]:
                left = self._int_nak_left.get(ep)
                if left is None:
                    left = self.int_naks
                if left > 0:
                    self._int_nak_left[ep] = left - 1
                    self.stats["nak"] += 1
                    return "nak"
                return ("data", uc.DATA1 if self.in_toggle[ep] else uc.DATA0, self.in_q[ep][0])
            self.stats["nak"] += 1
            return "nak"
        return None

    def in_acked(self, ep):
        self.stats["ack"] += 1
        if ep == 0:
            if self.stage == "in":
                n = len(self.ep0_data[self.ep0_off:self.ep0_off + self.mps0])
                self.ep0_off += n
                self.ep0_toggle ^= 1
                done = self.ep0_off >= len(self.ep0_data)
                if done and (n < self.mps0 or len(self.ep0_data) == self.ep0_len):
                    self.stage = "status_out"
            elif self.stage == "status_in":
                if self.pending_addr is not None:
                    self.addr = self.pending_addr
                    self.pending_addr = None
                self.stage = None
        else:
            self.delivered[ep].append(self.in_q[ep].popleft())
            self.in_toggle[ep] ^= 1
            self._int_nak_left.pop(ep, None)

    def in_not_acked(self, ep):
        self.stats["retry"] += 1

    def ping(self, ep):
        """High-speed PING: is there room for an OUT?"""
        if ep != 0:
            return None
        self.stats["ping"] = self.stats.get("ping", 0) + 1
        return "ack"

    def out_data(self, ep, pid, payload, hs=False):
        """Returns 'ack', 'nak', 'stall', 'nyet' or None."""
        if ep != 0:
            return None
        if self.stage in ("status_out", "in"):
            self.stage = None
            return "ack"
        if self.stage == "out":
            self.ep0_out += payload
            self.out_received = self.ep0_out
            if len(self.ep0_out) >= self.ep0_len:
                self.stage = "status_in"
            if hs and self.nyet_out:
                self.stats["nyet"] = self.stats.get("nyet", 0) + 1
                return "nyet"               # taken, but PING before the next one
            return "ack"
        if self.stage == "stall":
            self.stats["stall"] += 1
            return "stall"
        return "ack"


def make_mouse(low_speed=False, mps0=8, hs_capable=False, name="mouse", interval=1):
    dd = device_desc(bcd_usb=0x0110 if low_speed else 0x0200, mps0=mps0, pid=0x0001)
    cd = config_desc([hid_interface(0, 0x81, len(MOUSE_REPORT_DESC), 2, mps=8,
                                    interval=10 if low_speed else interval)])
    q = None
    if hs_capable:
        q = struct.pack("<BBHBBBBBB", 10, 6, 0x0200, 0, 0, 0, 64, 1, 0)
    f = UsbFunction(name, dd, cd, ("Sim", "Sim Mouse"), {0: MOUSE_REPORT_DESC}, qualifier=q)
    f.add_in_ep(1)
    return f


def make_composite(name="combo", mps0=64):
    """Keyboard + mouse + a third HID interface: three interfaces, three IN endpoints."""
    dd = device_desc(mps0=mps0, pid=0x0002)
    cd = config_desc([
        hid_interface(0, 0x81, len(KBD_REPORT_DESC), 1, mps=8, interval=1),
        hid_interface(1, 0x82, len(MOUSE_REPORT_DESC), 2, mps=8, interval=1),
        hid_interface(2, 0x83, len(MOUSE_REPORT_DESC), 0, mps=16, interval=2, boot=0),
    ])
    f = UsbFunction(name, dd, cd, ("Sim", "Sim Composite"),
                    {0: KBD_REPORT_DESC, 1: MOUSE_REPORT_DESC, 2: MOUSE_REPORT_DESC})
    for ep in (1, 2, 3):
        f.add_in_ep(ep)
    return f


def mouse_report(buttons, dx, dy, wheel=0):
    return struct.pack("<Bhhb", buttons, dx, dy, wheel)


# ---- a mouse with a horizontal scroll byte (Consumer page, AC Pan) behind the wheel ----
# The stock mouse's report with one more byte: 7 bytes, 8 with a report ID in front.

def mouse_pan_desc(report_id=0):
    d = MOUSE_REPORT_DESC[:-2] + bytes([0x05, 0x0C, 0x0A, 0x38, 0x02, 0x95, 0x01, 0x81, 0x06,
                                        0xC0, 0xC0])
    if report_id:
        d = d[:6] + bytes([0x85, report_id]) + d[6:]
    return d


def make_mouse_pan(low_speed=False, mps0=8, hs_capable=False, name="mouse-pan", interval=1,
                   report_id=0):
    desc = mouse_pan_desc(report_id)
    dd = device_desc(bcd_usb=0x0110 if low_speed else 0x0200, mps0=mps0, pid=0x0004)
    cd = config_desc([hid_interface(0, 0x81, len(desc), 2, mps=8,
                                    interval=10 if low_speed else interval)])
    q = None
    if hs_capable:
        q = struct.pack("<BBHBBBBBB", 10, 6, 0x0200, 0, 0, 0, 64, 1, 0)
    f = UsbFunction(name, dd, cd, ("Sim", "Sim Mouse Pan"), {0: desc}, qualifier=q)
    f.add_in_ep(1)
    return f


def mouse_pan_report(buttons, dx, dy, wheel=0, pan=0, report_id=0):
    return (bytes([report_id]) if report_id else b"") + struct.pack("<Bhhbb", buttons, dx, dy, wheel, pan)


def unpack_pan(r, report_id=0):
    """(buttons, x, y, wheel, pan)"""
    if report_id:
        assert r[0] == report_id, r.hex()
        r = r[1:]
    return struct.unpack("<Bhhbb", r)


# ---- a mouse with 12-bit X and Y packed into three bytes ----------------------------
# 8 buttons, X in byte 1 and the low half of byte 2, Y in the high half of byte 2 and
# byte 3, an 8-bit wheel: 5 bytes, 6 with a report ID in front.

def mouse12_desc(report_id=0):
    d = [0x05, 0x01, 0x09, 0x02, 0xA1, 0x01]
    if report_id:
        d += [0x85, report_id]
    d += [0x09, 0x01, 0xA1, 0x00,
          0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00, 0x25, 0x01, 0x95, 0x08, 0x75, 0x01,
          0x81, 0x02,
          0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x16, 0x01, 0xF8, 0x26, 0xFF, 0x07, 0x75, 0x0C,
          0x95, 0x02, 0x81, 0x06,
          0x09, 0x38, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x01, 0x81, 0x06,
          0xC0, 0xC0]
    return bytes(d)


def make_mouse12(low_speed=False, mps0=8, hs_capable=False, name="mouse12", interval=1,
                 report_id=0):
    desc = mouse12_desc(report_id)
    dd = device_desc(bcd_usb=0x0110 if low_speed else 0x0200, mps0=mps0, pid=0x0003)
    cd = config_desc([hid_interface(0, 0x81, len(desc), 2, mps=8,
                                    interval=10 if low_speed else interval)])
    q = None
    if hs_capable:
        q = struct.pack("<BBHBBBBBB", 10, 6, 0x0200, 0, 0, 0, 64, 1, 0)
    f = UsbFunction(name, dd, cd, ("Sim", "Sim Mouse 12"), {0: desc}, qualifier=q)
    f.add_in_ep(1)
    return f


def mouse12_report(buttons, dx, dy, wheel=0, report_id=0):
    x, y = dx & 0xFFF, dy & 0xFFF
    body = bytes([buttons & 0xFF, x & 0xFF, (x >> 8) | ((y & 0x0F) << 4), y >> 4, wheel & 0xFF])
    return (bytes([report_id]) if report_id else b"") + body


def unpack12(r, report_id=0):
    """(buttons, x, y, wheel) of a packed 12-bit report, X and Y signed."""
    if report_id:
        assert r[0] == report_id, r.hex()
        r = r[1:]
    assert len(r) == 5, r.hex()
    s12 = lambda v: v - 4096 if v & 0x800 else v
    x = r[1] | ((r[2] & 0x0F) << 8)
    y = (r[2] >> 4) | (r[3] << 4)
    return r[0], s12(x), s12(y), r[4] - 256 if r[4] & 0x80 else r[4]

from usbdevice import UsbDevice                 # noqa: E402  (transport lives there)

FsLsDevice = UsbDevice
