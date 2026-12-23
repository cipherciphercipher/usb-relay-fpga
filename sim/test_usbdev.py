"""The USB serial-port device (rtl/usbdev/) on its own.

A simulated PC enumerates the device through the PHY model, sends the class requests a PC
sends when it opens a serial port, writes bytes and reads them back (sim/tb_usbdev.v loops
the byte stream), and the test checks that nothing illegal happened on the wire or on the
ULPI pins.
"""

import random

import usbcodec as uc
from bench import HOST_FAST, MS, US
from kernel import Dut, Sim
from ulpi_phy import UlpiPhy
from unit_sim import build
from usbhost import Host
from usbline import Bus

FILES = ["rtl/usbdev/usb_fs_rx.sv", "rtl/usbdev/usb_fs_tx.sv", "rtl/usbdev/usb_ep_demux.sv",
         "rtl/usbdev/usb_debug_ep0.sv", "rtl/usbdev/usb_cdc_acm.sv", "rtl/usbdev/usb3343_port.sv",
         "rtl/usbdev/usb_debug_device.sv", "sim/tb_usbdev.v"]

EP_OUT, EP_IN, MPS = 1, 2, 64


class DevBench:
    """PC -- wire -- PHY model -- device."""

    def __init__(self, seed=1):
        self.rng = random.Random(seed)
        self.sim = Sim(Dut(build("tb_usbdev", FILES)))
        self.bus = Bus(self.sim, "usb")
        self.phy = UlpiPhy(self.sim, "PHY", self.bus, 1, 0, 0, self.rng)
        self.host = Host(self.sim, self.bus, 0, self.rng, **HOST_FAST)
        self.sim.reset_dut()
        self.out_toggle = uc.DATA0
        self.in_toggle = uc.DATA0

    def run(self, gen, max_ps):
        proc = self.sim.spawn(gen, "test")
        self.sim.run(max_ps, until=proc)
        if proc.done:
            self.sim.run(20 * US)
        self.bus.finish()
        assert proc.done, f"not finished after {max_ps / MS:.0f} ms of bus time"
        return proc.result

    def bring_up(self):
        """Generator: connect, reset, enumerate.  Returns what the host read."""
        speed = yield from self.host.wait_connect()
        assert speed == "fs"
        self.host.open_port(speed)
        yield from self.host.reset()
        return (yield from self.host.enumerate(1))

    def write(self, data, max_naks=4000):
        """Generator: bulk OUT, in packets of up to 64 bytes."""
        for i in range(0, len(data), MPS):
            chunk = bytes(data[i:i + MPS])
            for _ in range(max_naks):
                r = yield from self.host.xact_out(1, EP_OUT, self.out_toggle, chunk)
                if r == "ack":
                    break
                assert r == "nak", f"bulk OUT answered {r}"
            else:
                raise AssertionError("bulk OUT: the device never took the packet")
            self.out_toggle = uc.DATA1 if self.out_toggle == uc.DATA0 else uc.DATA0

    def read(self, n, max_polls=4000):
        """Generator: bulk IN until n bytes have arrived.  Returns them and the packet sizes."""
        got, sizes = b"", []
        for _ in range(max_polls):
            if len(got) >= n:
                break
            r = yield from self.host.xact_in(1, EP_IN, payload_bits=8 * (MPS + 4))
            if r == "nak":
                continue
            assert isinstance(r, tuple), f"bulk IN answered {r}"
            if r[1] != self.in_toggle:
                continue                    # a repeat of a packet already taken
            self.in_toggle = uc.DATA1 if self.in_toggle == uc.DATA0 else uc.DATA0
            got += bytes(r[2])
            sizes.append(len(r[2]))
        assert len(got) >= n, f"bulk IN: {len(got)} of {n} bytes"
        return got, sizes

    def clean(self):
        assert not self.phy.errors, self.phy.errors
        assert not self.bus.contention, self.bus.contention
        assert self.phy.pin_fight_cycles == 0
        assert self.host.timeouts == 0 and self.host.crc_errors == 0


def test_enumerates_as_a_serial_port():
    b = DevBench()

    def go():
        yield from b.bring_up()
        st, dev = yield from b.host.control(1, 0x80, 0x06, 0x0100, 0, 18)
        assert st == "ok" and len(dev) == 18
        # class 02 / subclass 02 at the device level: what the Windows inbox serial
        # driver binds to without an INF
        assert dev[4] == 0x02 and dev[5] == 0x02
        assert dev[8] | (dev[9] << 8) == 0x1209 and dev[10] | (dev[11] << 8) == 0x0001
        st, cfg = yield from b.host.control(1, 0x80, 0x06, 0x0200, 0, 255)
        assert st == "ok" and cfg[1] == 0x02 and cfg[4] == 2          # two interfaces
        assert len(cfg) == cfg[2] | (cfg[3] << 8)
        return cfg

    cfg = b.run(go(), 400 * MS)
    eps = []
    i = 0
    while i < len(cfg):
        if cfg[i + 1] == 0x05:
            eps.append((cfg[i + 2], cfg[i + 3] & 3, cfg[i + 4] | (cfg[i + 5] << 8)))
        i += cfg[i]
    assert (0x01, 2, 64) in eps and (0x82, 2, 64) in eps            # bulk OUT, bulk IN
    assert any(a & 0x80 and t == 3 for a, t, _ in eps)                # the notification endpoint
    # the DP/DM swap for boards that cross D+ and D- was written to the PHY
    assert b.phy.regs.get(0x39) == 0x06
    assert b.phy.serial_entries == 1
    b.clean()


def test_serial_port_class_requests():
    b = DevBench(seed=2)
    coding = bytes([0x00, 0xC2, 0x01, 0x00, 0, 0, 8])                 # 115200 8N1

    def go():
        yield from b.bring_up()
        st, _ = yield from b.host.control(1, 0x21, 0x20, 0, 0, 7, data=coding)
        assert st == "ok"                                             # SET_LINE_CODING
        st, back = yield from b.host.control(1, 0xA1, 0x21, 0, 0, 7)
        assert st == "ok" and bytes(back) == coding                   # GET_LINE_CODING
        st, _ = yield from b.host.control(1, 0x21, 0x22, 3, 0, 0)
        assert st == "ok"                                             # SET_CONTROL_LINE_STATE

    b.run(go(), 400 * MS)
    b.clean()


def test_vendor_requests_of_a_ch343_driver_are_answered():
    """WCH's CH343 driver starts a port by reading 8 bytes with vendor request 0x5F and then
    setting the line format (0xA1) and the modem lines (0xA4) with no data.  None of them
    may stall, or the driver does not start the port; and the port still carries bytes."""
    b = DevBench(seed=5)

    def go():
        yield from b.bring_up()
        st, ver = yield from b.host.control(1, 0xC0, 0x5F, 0, 0, 8)
        assert st == "ok" and len(ver) == 8 and bytes(ver[2:]) == bytes(6)
        st, _ = yield from b.host.control(1, 0x40, 0xA1, 0xC38C, 0xFD07, 0)       # 8N1, 4,000,000 baud
        assert st == "ok"
        st, _ = yield from b.host.control(1, 0x40, 0xA4, 0xFF9F, 0, 0)            # DTR and RTS on
        assert st == "ok"
        st, reg = yield from b.host.control(1, 0xC0, 0x95, 0x2518, 0, 2)          # a register read
        assert st == "ok" and bytes(reg) == bytes(2)
        yield from b.write(b"km.version()\r\n")
        got, _ = yield from b.read(14)
        return bytes(ver), got

    ver, got = b.run(go(), 800 * MS)
    assert got == b"km.version()\r\n"
    assert ver[0] != 0 and ver[1] not in (0x01, 0x02, 0x18)      # a type the driver takes for a plain CH343
    b.clean()


def test_bytes_both_ways():
    b = DevBench(seed=3)
    rng = random.Random(7)
    blocks = [bytes([0x41]), b"km.move(10,-5)\r\n", bytes(rng.randrange(256) for _ in range(64)),
              bytes(rng.randrange(256) for _ in range(63)), bytes(rng.randrange(256) for _ in range(100))]

    def go():
        yield from b.bring_up()
        yield from b.host.control(1, 0x21, 0x22, 3, 0, 0)
        out = []
        for blk in blocks:
            yield from b.write(blk)
            got, sizes = yield from b.read(len(blk))
            out.append((got, sizes))
        return out

    out = b.run(go(), 1500 * MS)
    for blk, (got, sizes) in zip(blocks, out):
        assert got == blk
        assert all(s <= MPS for s in sizes)
    b.clean()


def test_holds_bytes_back_when_the_pc_does_not_read():
    """With the loop-back full (nothing read), the device must refuse more bytes with NAK
    and lose none of them once the PC reads again.  Before it refuses it has taken many
    packets: its FIFO holds a kilobyte, so a reader that is slow (timed steps) always has
    its next commands waiting."""
    b = DevBench(seed=4)
    rng = random.Random(9)
    data = bytes(rng.randrange(256) for _ in range(24 * MPS))

    def go():
        yield from b.bring_up()
        naks = 0
        sent = 0
        # write without reading until the device stops taking packets
        while sent < len(data):
            r = yield from b.host.xact_out(1, EP_OUT, b.out_toggle, data[sent:sent + MPS])
            if r == "ack":
                b.out_toggle = uc.DATA1 if b.out_toggle == uc.DATA0 else uc.DATA0
                sent += MPS
                naks = 0
            else:
                assert r == "nak"
                naks += 1
                if naks >= 20:
                    break
        assert 10 * MPS <= sent < len(data), f"the device took {sent} of {len(data)} bytes unread"
        got, _ = yield from b.read(sent)
        yield from b.write(data[sent:])
        rest, _ = yield from b.read(len(data) - sent)
        return got + rest

    assert b.run(go(), 12000 * MS) == data
    b.clean()
