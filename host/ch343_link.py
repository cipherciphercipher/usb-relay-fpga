"""Talk to the FPGA through a CH343 USB-to-serial module (the second PC's side).

The CH343 shows up as an ordinary COM port with Windows' built-in serial driver, so
nothing is installed.  Needs only Python and pyserial.

    python host/ch343_link.py list
    python host/ch343_link.py echo  --port COM5 [--switch 4000000] [--count 1000] [--flow]
    python host/ch343_link.py send  --port COM5 [--switch 4000000] "km.version()\\r\\n"

`echo` checks a build that loops every received byte back (syn/cynthion_uart_check.v).
`--switch` sends the MAKCU baud-change frame at 115200 and then reopens the port at the new
rate, the way MAKCU software does.  `--flow` turns on RTS/CTS (only if those wires are
connected and the FPGA build has flow control on).

Not yet run against real hardware: checked only against pyserial's loop:// port.
"""

import argparse
import os
import sys
import time

import serial
from serial.tools import list_ports

WCH_VID = 0x1A86
DEFAULT_BAUD = 115200


def makcu_frame(baud):
    """The MAKCU baud-change frame: DE AD 05 00 A5 + rate (4 bytes, little-endian)."""
    return bytes([0xDE, 0xAD, 0x05, 0x00, 0xA5]) + int(baud).to_bytes(4, "little")


def find_ports():
    """Serial ports, WCH (CH34x) ones first: [(device, description, is_wch)]."""
    ports = [(p.device, p.description, p.vid == WCH_VID) for p in list_ports.comports()]
    return sorted(ports, key=lambda p: (not p[2], p[0]))


def open_port(port, baud=DEFAULT_BAUD, flow=False, timeout=0.5):
    """Open a COM port (or a pyserial URL such as loop://) at 8N1."""
    return serial.serial_for_url(port, baudrate=baud, bytesize=8, parity="N", stopbits=1,
                                 rtscts=flow, timeout=timeout)


def switch_baud(ser, baud, settle=0.05):
    """Send the MAKCU baud-change frame at the current rate, then follow it."""
    ser.write(makcu_frame(baud))
    ser.flush()                 # wait until the frame has left the PC
    time.sleep(settle)          # and the CH343's own buffer
    ser.baudrate = baud
    ser.reset_input_buffer()


def echo_test(ser, count=1000, chunk=64):
    """Send `count` random bytes and check each comes back.  Returns (ok, sent, got)."""
    data = os.urandom(count)
    got = bytearray()
    for i in range(0, count, chunk):
        part = data[i:i + chunk]
        ser.write(part)
        want = len(got) + len(part)
        while len(got) < want:
            r = ser.read(want - len(got))
            if not r:
                break
            got += r
    return bytes(got) == data, data, bytes(got)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list", help="list serial ports, CH34x first")
    for name in ("echo", "send"):
        p = sub.add_parser(name)
        p.add_argument("--port", required=True, help="e.g. COM5 (or loop:// for a dry run)")
        p.add_argument("--baud", type=int, default=DEFAULT_BAUD)
        p.add_argument("--switch", type=int, metavar="BAUD",
                       help="send the MAKCU baud-change frame, then use this rate")
        p.add_argument("--flow", action="store_true", help="RTS/CTS flow control")
        if name == "echo":
            p.add_argument("--count", type=int, default=1000)
        else:
            p.add_argument("text", help="bytes to send; \\r \\n \\xNN escapes are understood")
            p.add_argument("--wait", type=float, default=0.5, help="seconds to read replies")
    a = ap.parse_args(argv)

    if a.cmd == "list":
        for dev, desc, wch in find_ports():
            print(f"{dev:10s} {'CH34x ' if wch else '      '}{desc}")
        return 0

    with open_port(a.port, a.baud, a.flow) as ser:
        if a.switch:
            switch_baud(ser, a.switch)
        if a.cmd == "echo":
            t0 = time.perf_counter()
            ok, sent, got = echo_test(ser, a.count)
            dt = time.perf_counter() - t0
            print(f"{'PASS' if ok else 'FAIL'}: {len(got)}/{len(sent)} bytes back at "
                  f"{ser.baudrate} bit/s in {dt:.2f} s")
            if not ok:
                bad = next((i for i, (x, y) in enumerate(zip(sent, got)) if x != y), len(got))
                print(f"first difference at byte {bad}")
            return 0 if ok else 1
        data = a.text.encode("latin-1").decode("unicode_escape").encode("latin-1")
        ser.write(data)
        end = time.monotonic() + a.wait
        reply = bytearray()
        while time.monotonic() < end:
            reply += ser.read(ser.in_waiting or 1)
        print(repr(bytes(reply)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
