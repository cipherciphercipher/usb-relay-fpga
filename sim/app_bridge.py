"""Stand-in for the FPGA, for testing the PC apps (apps/) without hardware.

    python sim/app_bridge.py [--port0 7650] [--port1 7651] [--seed 1] [--no-hand]
                             [--lose N] [--twice N]

Two TCP ports, one per lane:

  port0  app0 lane: binary frames (docs/APPS.md): HELLO, EPTABLE, LAYOUT, CONFIG,
         COUNTERS, the REPORT/ADD stream, and GET / STREAM / SET from the PC.
  port1  app1 lane: km.* text, answered the way rtl/km_cmd.v answers.

Behind them is a simulated mouse polled 1000 times a second.  A simulated hand makes a
stroke every now and then; between strokes the mouse is idle and sends nothing.  Added
movement goes into the mouse's next report, or, when the mouse is idle, into a report
the stand-in makes itself (flagged in the ADD frame), as the FPGA does.  km.move adds at
once; a move with a spread time and km.curve / km.play are handed out over time, like
rtl/curve_render.v.

This is plain Python, not the RTL.  It follows the same rules so the apps can be
written and tested first; it is not evidence about the FPGA.

--lose N drops every Nth piece of added movement and --twice N adds every Nth piece
twice: faults for the apps' delivery check to find.
"""

import argparse
import math
import random
import re
import selectors
import socket
import struct
import sys
import time

PROTO = 1
FW = 0x0001
T_HELLO, T_EPTABLE, T_LAYOUT, T_CONFIG = 0x01, 0x02, 0x03, 0x04
T_REPORT, T_ADD, T_COUNTERS = 0x10, 0x11, 0x20
T_GET, T_STREAM, T_SET = 0x30, 0x31, 0x32
K_STREAM, K_ADD_INPUT, K_MAX_STEP, K_SLOT = 1, 2, 3, 4
LAYOUT = ((0, 8), (8, 16), (24, 16), (40, 8))       # buttons, x, y, wheel: bit offset, width
REPORT_ID = 0                                       # last byte of LAYOUT: 0 = reports have no ID byte
REPORT_US = 1000
BUTTONS = {"left": 0, "right": 1, "middle": 2, "side1": 3, "side2": 4, "ms1": 3, "ms2": 4}


def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def frame(kind, payload=b""):
    body = bytes([kind, len(payload)]) + payload
    return b"\xA5\x5A" + body + bytes([crc8(body)])


class Hand:
    """Strokes with a smooth speed curve, a bow to one side and a little noise."""

    def __init__(self, rng, on):
        self.rng, self.on = rng, on
        self.steps = []
        self.next_at = 300_000

    def tick(self, now):
        if not self.on:
            return 0, 0
        if not self.steps and now >= self.next_at:
            r = self.rng
            dx, dy = r.uniform(-600, 600), r.uniform(-400, 400)
            dist = max(40.0, math.hypot(dx, dy))
            n = max(8, int(60 + 45 * math.log2(1 + dist) + r.gauss(0, 12)))
            bow = (0.04 + r.gauss(0, 0.03)) * dist
            ux, uy = dx / dist, dy / dist
            qx = qy = 0
            for k in range(1, n + 1):
                tau = k / n
                s = 10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5
                side = bow * math.sin(math.pi * s) + (0 if k == n else r.gauss(0, 0.4))
                rx, ry = round(s * dx + uy * side), round(s * dy - ux * side)
                self.steps.append((rx - qx, ry - qy))
                qx, qy = rx, ry
            self.next_at = now + n * REPORT_US + int(r.uniform(180_000, 450_000))
        return self.steps.pop(0) if self.steps else (0, 0)


class Fpga:
    def __init__(self, a):
        self.rng = random.Random(a.seed)
        self.hand = Hand(self.rng, not a.no_hand)
        self.lose, self.twice = a.lose, a.twice
        self.now = 0                    # microseconds
        self.gen = 1
        self.cfg = {K_STREAM: 0, K_ADD_INPUT: 1, K_MAX_STEP: 16383, K_SLOT: 8}
        self.acc = [0, 0, 0]            # waiting to be added: x, y, wheel
        self.btn_set = 0
        self.btn_dirty = False
        self.seq = 0
        self.n_pkt = self.n_nak = self.takes = 0
        self.mem = {}                   # curve steps: index -> (dt_us, dx, dy)
        self.queue = []                 # steps being played: [dt, dx, dy, t_done, x_out, y_out]
        self.echo = True
        self.out0 = bytearray()

    # ---- movement over time (curve_render.v) ----
    def render(self, dt):
        while dt > 0 and self.queue:
            s = self.queue[0]
            use = min(dt, s[0] - s[3])
            s[3] += use
            dt -= use
            for i, total in ((0, s[1]), (1, s[2])):
                due = total if s[3] >= s[0] else int(total * s[3] / s[0])
                self.acc[i] += due - s[4 + i]
                s[4 + i] = due
            if s[3] >= s[0]:
                self.queue.pop(0)

    # ---- one poll of the mouse ----
    def poll(self):
        self.now += REPORT_US
        self.render(REPORT_US)
        rx, ry = self.hand.tick(self.now)
        self.n_pkt += 1
        lim = self.cfg[K_MAX_STEP]
        take = [0, 0, 0]
        if self.cfg[K_ADD_INPUT]:
            take = [max(-lim, min(lim, v)) for v in self.acc]
            take[2] = max(-127, min(127, self.acc[2]))
        idle = (rx, ry) == (0, 0)
        if idle and not any(take) and not self.btn_dirty:
            self.n_nak += 1
            return
        self.acc = [a - t for a, t in zip(self.acc, take)]
        sent = list(take)
        if any(take):
            self.takes += 1
            if self.lose and self.takes % self.lose == 0:
                sent = [0, 0, 0]
            elif self.twice and self.takes % self.twice == 0:
                sent = [2 * v for v in take]
        self.btn_dirty = False
        self.seq = (self.seq + 1) & 0xFFFF
        if self.cfg[K_STREAM]:
            if any(sent):
                self.out0 += frame(T_ADD, struct.pack("<HhhbBB", self.seq, sent[0], sent[1], sent[2],
                                                      self.btn_set, int(idle)))
            rpt = struct.pack("<Bhhb", self.btn_set, rx + sent[0], ry + sent[1], sent[2])
            self.out0 += frame(T_REPORT, struct.pack("<BBHI", 0, 2, self.seq, self.now & 0xFFFFFFFF) + rpt)

    # ---- app0 lane ----
    def hello(self):
        return frame(T_HELLO, struct.pack("<BHI", PROTO, FW, self.gen))

    def answer(self, what):
        if what == T_HELLO:
            return self.hello()
        if what == T_EPTABLE:
            return frame(T_EPTABLE, bytes([1, 0, 1, 1, 2, 1]))
        if what == T_LAYOUT:
            body = bytes([0]) + b"".join(struct.pack("<HB", o, w) for o, w in LAYOUT)
            body += bytes([REPORT_ID])
            return frame(T_LAYOUT, body) + frame(T_LAYOUT)
        if what == T_CONFIG:
            return frame(T_CONFIG, b"".join(struct.pack("<BI", k, v) for k, v in sorted(self.cfg.items())))
        if what == T_COUNTERS:
            return frame(T_COUNTERS, struct.pack("<HBBBBH", self.n_pkt & 0xFFFF, 0, 0, self.n_nak & 0xFF,
                                                 0, len(self.queue) & 0xFFFF))
        return b""

    def frame_in(self, kind, p):
        if kind == T_GET and len(p) == 1:
            self.out0 += self.answer(p[0])
        elif kind == T_STREAM and len(p) == 1:
            self.cfg[K_STREAM] = int(p[0] != 0)
        elif kind == T_SET and len(p) == 5:
            k, v = struct.unpack("<BI", p)
            if k in self.cfg:
                self.cfg[k] = v
            self.gen += 1
            self.out0 += self.hello()

    # ---- app1 lane ----
    def km(self, line):
        """One command; returns the bytes to send back."""
        m = re.fullmatch(r"(?:km)?\.?([a-z_0-9+-]+)\((.*)\)", line.strip(), re.I)
        echo = (line.strip() + "\r\n") if self.echo else ""
        if not m:
            return (echo + "ERR\r\n>>> ").encode()
        name = m.group(1).lower()
        try:
            a = [int(x) for x in m.group(2).split(",") if x.strip()]
        except ValueError:
            return (echo + "ERR\r\n>>> ").encode()
        val = None
        ok = True
        if name == "version":
            return b"km.MAKCU\r\n>>> "
        elif name == "move" and len(a) >= 2:
            # one move carries 16 bits a side; more is cut down, as the decoder does
            x, y = (max(-32768, min(32767, v)) for v in a[:2])
            if len(a) >= 3 and a[2] > 0:
                self.queue.append([min(a[2], 1000) * 1000, x, y, 0, 0, 0])
            else:
                self.acc[0] += x
                self.acc[1] += y
        elif name == "wheel" and len(a) == 1:
            self.acc[2] += a[0]
        elif name in BUTTONS:
            bit = 1 << BUTTONS[name]
            if not a:
                val = 2 if self.btn_set & bit else 0
            else:
                new = (self.btn_set | bit) if a[0] else (self.btn_set & ~bit)
                self.btn_dirty |= new != self.btn_set
                self.btn_set = new
        elif name == "curve":
            ok = (len(a) == 4 and 0 <= a[0] <= 2047 and 1 <= a[1] <= 4095
                  and -2048 <= a[2] <= 2047 and -2048 <= a[3] <= 2047)
            if ok:
                self.mem[a[0]] = (a[1], a[2], a[3])
        elif name == "play":
            if not a:
                val = int(bool(self.queue))
            else:
                ok = len(a) >= 2 and 0 <= a[0] <= 2047 and 1 <= a[1] and a[0] + a[1] <= 2048
                if ok and not self.queue:
                    for i in range(a[0], a[0] + a[1]):
                        dt, dx, dy = self.mem.get(i, (1, 0, 0))
                        self.queue.append([dt, dx, dy, 0, 0, 0])
        elif name == "stop":
            self.queue.clear()
        elif name == "echo" and a:
            self.echo = bool(a[0])
        elif name == "moving":
            val = int(any(self.acc) or bool(self.queue))
        else:
            ok = False
        if not ok:
            return (echo + "ERR\r\n>>> ").encode()
        if val is None:
            return (echo + ">>> ").encode() if self.echo else b""
        return (echo + f"{val}\r\n>>> ").encode()


class Conn:
    def __init__(self, sock, lane):
        self.sock, self.lane = sock, lane
        self.rx = bytearray()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port0", type=int, default=7650)
    ap.add_argument("--port1", type=int, default=7651)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--no-hand", action="store_true", help="the simulated mouse never moves")
    ap.add_argument("--lose", type=int, default=0)
    ap.add_argument("--twice", type=int, default=0)
    a = ap.parse_args()

    fpga = Fpga(a)
    sel = selectors.DefaultSelector()
    for lane, port in ((0, a.port0), (1, a.port1)):
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("127.0.0.1", port))
        s.listen(4)
        s.setblocking(False)
        sel.register(s, selectors.EVENT_READ, ("listen", lane))
    print(f"bridge ready: app0 lane {a.port0}, app1 lane {a.port1}", flush=True)

    conns = []
    start = time.perf_counter()
    polls = 0
    last_hello = 0.0

    def drop(c):
        sel.unregister(c.sock)
        c.sock.close()
        conns.remove(c)

    while True:
        for key, _ in sel.select(timeout=0.0005):
            kind, lane = key.data if isinstance(key.data, tuple) else ("conn", None)
            if kind == "listen":
                sock, _ = key.fileobj.accept()
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                sock.setblocking(False)
                c = Conn(sock, lane)
                conns.append(c)
                sel.register(sock, selectors.EVENT_READ, c)
                if lane == 0:
                    fpga.out0 += fpga.hello()
                continue
            c = key.data
            try:
                data = c.sock.recv(65536)
            except (BlockingIOError, InterruptedError):
                continue
            except OSError:
                data = b""
            if not data:
                drop(c)
                continue
            c.rx += data
            if c.lane == 0:
                while True:
                    i = c.rx.find(b"\xA5\x5A")
                    if i < 0:
                        del c.rx[:max(0, len(c.rx) - 1)]
                        break
                    del c.rx[:i]
                    if len(c.rx) < 5 or len(c.rx) < 5 + c.rx[3]:
                        break
                    n = c.rx[3]
                    if crc8(c.rx[2:4 + n]) == c.rx[4 + n]:
                        fpga.frame_in(c.rx[2], bytes(c.rx[4:4 + n]))
                    del c.rx[:5 + n]
            else:
                while b")" in c.rx:
                    i = c.rx.index(b")")
                    line = bytes(c.rx[:i + 1]).decode("latin1").replace("\r", "").replace("\n", "")
                    del c.rx[:i + 1]
                    try:
                        c.sock.sendall(fpga.km(line))
                    except OSError:
                        drop(c)
                        break

        # the mouse is polled 1000 times a second of wall-clock time; catch up if the
        # process was not scheduled for a while
        due = int((time.perf_counter() - start) * 1_000_000 / REPORT_US)
        while polls < due:
            fpga.poll()
            polls += 1
        if time.perf_counter() - last_hello > 1.0:
            last_hello = time.perf_counter()
            fpga.out0 += fpga.hello()
        if fpga.out0:
            data = bytes(fpga.out0)
            fpga.out0.clear()
            for c in [c for c in conns if c.lane == 0]:
                try:
                    c.sock.setblocking(True)
                    c.sock.sendall(data)
                    c.sock.setblocking(False)
                except OSError:
                    drop(c)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
