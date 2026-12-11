"""Control link (rtl/ctrl_link.v): serial bits in, adding-input commands out.

The second PC's bytes arrive as a UART waveform (as a CH343 would send them); what is
checked is the a_cmd word that goes to the relay core, and the reply waveform.  Together
with test_add_hs.py, which drives the same a_cmd word into the whole relay, this covers
the path from a typed command to a changed report.
"""

from unit_sim import Unit

BIT = 15                                # 60 MHz / 4 Mbaud


class Link:
    def __init__(self):
        self.u = Unit("tb_ctrl", ["rtl/uart_link.v", "rtl/km_cmd.v", "rtl/curve_render.v",
                                  "rtl/app_stream.v", "rtl/ctrl_link.v", "sim/tb_ctrl.v"],
                      ("uart_rx", "dev_attached", "a_stat", "ep_table"), ("rst",),
                      ("uart_tx", "a_cmd"))
        self.u.set("uart_rx", 1)
        self.u.set("dev_attached", 1)
        self.u.set("a_stat", 0)
        self.u.set("ep_table", 0)
        for _ in range(4):
            self.u.clock(rst=1)
        self.out = bytearray()          # bytes decoded from uart_tx, as they come
        self.n, self._t, self._bits = 0, None, []
        self.mark = 0                   # where in self.out the answer to the last send begins
        self.ev = []
        for _ in range(200):
            self.clock()

    def clock(self):
        u = self.u
        v = u.get("a_cmd")
        if v & 1:
            x, y = (v >> 4) & 0xFFFF, (v >> 20) & 0xFFFF
            self.ev.append(("mv", (v >> 1) & 3, x - 65536 if x & 0x8000 else x,
                            y - 65536 if y & 0x8000 else y))
        if (v >> 57) & 1:
            self.ev.append(("key", (v >> 60) & 0xFFFF, (v >> 76) & 7))
        u.clock()
        self.n += 1
        tx = u.get("uart_tx")               # each bit is sampled in its middle
        if self._t is None:
            if tx == 0:
                self._t, self._bits = self.n, []
        else:
            d = self.n - self._t
            if d % BIT == BIT // 2 and d > BIT:
                self._bits.append(tx)
                if len(self._bits) == 9:
                    assert tx == 1, "stop bit"
                    self.out.append(sum(b << k for k, b in enumerate(self._bits[:8])))
                    self._t = None

    def levels(self):
        v = self.u.get("a_cmd")
        return (v >> 36) & 31, (v >> 41) & 31, (v >> 46) & 31, (v >> 51) & 63

    def send(self, data, idle=15000, reply=True):
        while self._t is not None:          # let a byte that is on its way finish
            self.clock()
        self.ev, self.mark = [], len(self.out)
        for byte in data:
            for bit in [0] + [(byte >> i) & 1 for i in range(8)] + [1]:
                self.u.set("uart_rx", bit)
                for _ in range(BIT):
                    self.clock()
        for _ in range(idle):
            self.clock()
        return self.ev, (self.reply() if reply else None)

    def reply(self):
        """What came back, without the app0 lane's frames (A5 5A type len payload crc),
        which share the port and are tested in test_app_stream.py."""
        while self._t is not None:
            self.clock()
        d, out, i = bytes(self.out), bytearray(), 0
        while i < len(d):
            if d[i] == 0xA5 and i + 3 < len(d) and d[i + 1] == 0x5A:
                i += 5 + d[i + 3]
            else:
                if i >= self.mark:
                    out.append(d[i])
                i += 1
        return bytes(out)


def test_commands_arrive_as_events_and_are_answered():
    k = Link()
    ev, tx = k.send(b"km.move(10,-5)")
    assert ev == [("mv", 0, 10, -5)] and tx == b"km.move(10,-5)\r\n>>> "
    ev, tx = k.send(b"km.wheel(3)km.down('w')km.left(1)")
    assert ev == [("mv", 1, 3, 0), ("key", 0x1A, 1)]
    assert k.levels() == (0b00001, 0, 0, 0)
    ev, tx = k.send(b"km.lock_my(1)km.lock_mr(1)km.left(0)")
    assert k.levels() == (0, 0, 0b00010, 0b001100)
    # status coming back from the relay: the real mouse holds the middle button
    k.u.set("a_stat", 0b00100)
    ev, tx = k.send(b"km.middle()")
    assert tx == b"km.middle()\r\n1\r\n>>> "


def test_many_moves_back_to_back():
    """A burst of moves with no gap between the bytes: every one must come out, once."""
    k = Link()
    n = 60
    data = b"".join(b".move(%d,%d)" % (i, -i) for i in range(1, n + 1))
    ev, tx = k.send(data, idle=60000)
    assert ev == [("mv", 0, i, -i) for i in range(1, n + 1)]


def test_spread_move_and_stored_curve():
    """A spread move comes out as single counts over its time, a plain move sent while
    it is running is not lost, and a stored curve plays back with exact totals.
    The wrapper runs 2 clocks per microsecond and 10 microseconds per millisecond."""
    k = Link()
    ev, tx = k.send(b"km.move(300,-120,50)km.move(7,7)", idle=6000)
    xy = [(e[2], e[3]) for e in ev if e[0] == "mv" and e[1] == 0]
    assert (7, 7) in xy
    rest = [p for p in xy if p != (7, 7)]
    assert all(abs(x) <= 1 and abs(y) <= 1 for x, y in rest) and len(rest) >= 300
    assert (sum(x for x, _ in rest), sum(y for _, y in rest)) == (300, -120)

    steps = [(40 + i, 3 * i - 20, 15 - i) for i in range(12)]
    data = b"".join(b"km.curve(%d,%d,%d,%d)" % (100 + i, dt, dx, dy)
                    for i, (dt, dx, dy) in enumerate(steps))
    ev, tx = k.send(data + b"km.play(100,12)", idle=8000)
    xy = [(e[2], e[3]) for e in ev if e[0] == "mv"]
    assert (sum(x for x, _ in xy), sum(y for _, y in xy)) == (sum(s[1] for s in steps),
                                                               sum(s[2] for s in steps))
    assert tx.count(b"ERR") == 0

    # stop: a long curve is cut short, and a move after it is clean
    ev, tx = k.send(b"km.move(1000,1000,100)", idle=300, reply=False)
    ev2, tx = k.send(b"km.stop()km.move(3,4)", idle=8000, reply=False)
    got = [(e[2], e[3]) for e in ev + ev2 if e[0] == "mv"]
    assert got[-1] == (3, 4)
    assert sum(x for x, _ in got[:-1]) < 1000


def test_play_while_running_is_refused():
    """A stored curve played while a spread move is still running is answered ERR, and the
    move that was running still arrives whole; a later play, once idle, runs."""
    k = Link()
    k.send(b"km.curve(0,1000,50,0)")
    ev, tx = k.send(b"km.move(300,0,1000)km.play(0,1)", idle=30000)
    assert tx.count(b"ERR") == 1 and sum(e[2] for e in ev if e[0] == "mv") == 300
    ev, tx = k.send(b"km.play(0,1)", idle=4000)
    assert b"ERR" not in tx and sum(e[2] for e in ev if e[0] == "mv") == 50


def test_baud_follows_the_serial_port():
    """km.baud() reports the rate the serial port is running at, not a fixed 115200."""
    from uart_sim import makcu_frame
    k = Link()
    k.send(makcu_frame(4_000_000), idle=2000, reply=False)
    ev, tx = k.send(b"km.baud()")
    assert tx == b"km.baud()\r\n4000000\r\n>>> "
    # the reset value comes from BAUD_DEFAULT (4 Mbaud in this wrapper), not 115200
    k2 = Link()
    ev, tx = k2.send(b"km.baud()")
    assert tx == b"km.baud()\r\n4000000\r\n>>> "
