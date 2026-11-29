"""USB 2.0 packet encoding and decoding (chapter 8), independent of any bus model."""

OUT, IN, SOF, SETUP = 0x1, 0x9, 0x5, 0xD
DATA0, DATA1, DATA2, MDATA = 0x3, 0xB, 0x7, 0xF
ACK, NAK, STALL, NYET = 0x2, 0xA, 0xE, 0x6
PRE, ERR, SPLIT, PING = 0xC, 0xC, 0x8, 0x4

PID_NAMES = {OUT: "OUT", IN: "IN", SOF: "SOF", SETUP: "SETUP", DATA0: "DATA0", DATA1: "DATA1",
             DATA2: "DATA2", MDATA: "MDATA", ACK: "ACK", NAK: "NAK", STALL: "STALL",
             NYET: "NYET", PRE: "PRE/ERR", SPLIT: "SPLIT", PING: "PING"}

TOKEN_PIDS = (OUT, IN, SOF, SETUP, PING)
DATA_PIDS = (DATA0, DATA1, DATA2, MDATA)
HANDSHAKE_PIDS = (ACK, NAK, STALL, NYET)


def pid_byte(pid):
    return (pid & 0xF) | ((~pid & 0xF) << 4)


def crc5(value, nbits=11):
    crc = 0x1F
    for i in range(nbits):
        if ((value >> i) ^ crc) & 1:
            crc = (crc >> 1) ^ 0x14
        else:
            crc >>= 1
    return crc ^ 0x1F


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF


def token(pid, addr, ep):
    v = (addr & 0x7F) | ((ep & 0xF) << 7)
    v |= crc5(v) << 11
    return bytes([pid_byte(pid), v & 0xFF, v >> 8])


def sof(frame):
    v = frame & 0x7FF
    v |= crc5(v) << 11
    return bytes([pid_byte(SOF), v & 0xFF, v >> 8])


def split(hub_addr, sc, port, s, e, et):
    """SPLIT token.  sc: 0 start / 1 complete.  et: 0 control, 1 iso, 2 bulk, 3 interrupt."""
    v = (hub_addr & 0x7F) | (sc << 7) | ((port & 0x7F) << 8) | (s << 15) | (e << 16) | (et << 17)
    v |= crc5(v, 19) << 19
    return bytes([pid_byte(SPLIT), v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF])


def data(pid, payload=b""):
    c = crc16(payload)
    return bytes([pid_byte(pid)]) + bytes(payload) + bytes([c & 0xFF, c >> 8])


def handshake(pid):
    return bytes([pid_byte(pid)])


class Packet:
    """A decoded packet."""

    def __init__(self, raw):
        self.raw = bytes(raw)
        self.ok = False
        self.pid = None
        self.error = None
        r = self.raw
        if not r:
            self.error = "empty"
            return
        if (r[0] & 0xF) != (~(r[0] >> 4) & 0xF):
            self.error = "pid check"
            return
        self.pid = r[0] & 0xF
        if self.pid in TOKEN_PIDS:
            if len(r) != 3:
                self.error = "token length"
                return
            v = r[1] | (r[2] << 8)
            if crc5(v & 0x7FF) != v >> 11:
                self.error = "crc5"
                return
            self.addr = v & 0x7F
            self.ep = (v >> 7) & 0xF
            self.frame = v & 0x7FF
        elif self.pid == SPLIT and len(r) == 4:
            v = r[1] | (r[2] << 8) | (r[3] << 16)
            if crc5(v & 0x7FFFF, 19) != v >> 19:
                self.error = "crc5"
                return
            self.addr = v & 0x7F
            self.sc = (v >> 7) & 1
            self.port = (v >> 8) & 0x7F
            self.s = (v >> 15) & 1
            self.e = (v >> 16) & 1
            self.et = (v >> 17) & 3
        elif self.pid in DATA_PIDS:
            if len(r) < 3:
                self.error = "data length"
                return
            self.payload = r[1:-2]
            if crc16(self.payload) != r[-2] | (r[-1] << 8):
                self.error = "crc16"
                return
        else:                       # handshake, PRE/ERR
            if len(r) != 1:
                self.error = "handshake length"
                return
        self.ok = True

    @property
    def name(self):
        return PID_NAMES.get(self.pid, "?")

    def __repr__(self):
        return f"<{self.name} {self.raw.hex()}{' ERR:' + self.error if self.error else ''}>"


# ---- line coding (full / low speed) ------------------------------------------------

SYNC_BITS = [0, 0, 0, 0, 0, 0, 0, 1]


def stuff(bits):
    out = []
    ones = 0
    for b in bits:
        out.append(b)
        if b:
            ones += 1
            if ones == 6:
                out.append(0)
                ones = 0
        else:
            ones = 0
    return out


def to_bits(raw):
    return [(b >> i) & 1 for b in raw for i in range(8)]


def encode_levels(raw):
    """SYNC + packet -> list of line levels, one per bit time.  True = K, False = J."""
    levels = []
    k = False
    for b in stuff(SYNC_BITS + to_bits(raw)):
        if not b:
            k = not k
        levels.append(k)
    return levels


def _stuff_table():
    tab = []
    for ones_in in range(6):
        row = []
        for byte in range(256):
            n = 0
            ones = ones_in
            for i in range(8):
                n += 1
                if (byte >> i) & 1:
                    ones += 1
                    if ones == 6:
                        n += 1
                        ones = 0
                else:
                    ones = 0
            row.append((n, ones))
        tab.append(row)
    return tab


_STUFF = _stuff_table()


class StuffCounter:
    """Running count of wire bits (data + stuffed bits) as bytes are added after SYNC."""

    def __init__(self):
        self.ones = 1               # SYNC ends in a one
        self.bits = 0

    def add(self, byte):
        n, self.ones = _STUFF[self.ones][byte]
        self.bits += n
        return n


def stuffed_bit_count(raw):
    """Bits on the wire for the packet body (PID onwards), stuffing included, no SYNC/EOP."""
    c = StuffCounter()
    for b in raw:
        c.add(b)
    return c.bits


def decode_runs(runs):
    """Decode a packet from run lengths (bit times between line transitions, first run
    starting at the J->K edge of SYNC).  Returns (bytes or None, error or None)."""
    bits = []
    for n in runs:
        if n < 1 or n > 7:
            return None, f"run of {n} bit times"
        bits.append(0)
        bits.extend([1] * (n - 1))
    out = []
    ones = 0
    for b in bits:
        if ones == 6:
            if b:
                return None, "bit stuff error"
            ones = 0
            continue
        out.append(b)
        ones = ones + 1 if b else 0
    if out[:8] != SYNC_BITS:
        return None, "bad sync"
    body = out[8:]
    if len(body) % 8 or not body:
        return None, f"{len(body)} bits after sync"
    raw = bytes(sum(body[i + j] << j for j in range(8)) for i in range(0, len(body), 8))
    return raw, None


def self_test():
    assert crc16(b"123456789") == 0xB4C8
    v = int.from_bytes(b"123456789", "little")
    assert crc5(v, 72) == 0x19
    assert token(SETUP, 0, 0).hex() == "2d0010"         # as seen on any bus analyser
    assert token(IN, 1, 0).hex() == "6901e8"
    assert Packet(token(SETUP, 0x15, 0xE)).ok
    assert Packet(data(DATA0, bytes(range(8)))).payload == bytes(range(8))
    assert Packet(split(5, 1, 3, 0, 0, 3)).port == 3
    for raw in (handshake(ACK), token(IN, 127, 15), data(DATA1, b"\xff" * 9), data(DATA0, b"")):
        assert stuffed_bit_count(raw) == len(stuff(SYNC_BITS + to_bits(raw))) - 8
        lv = encode_levels(raw)
        runs = []
        n = 1
        for a, b in zip(lv, lv[1:]):
            if a == b:
                n += 1
            else:
                runs.append(n)
                n = 1
        runs.append(n)
        got, err = decode_runs(runs)
        assert got == raw, (raw, got, err)


if __name__ == "__main__":
    self_test()
    print("usbcodec self-test OK")
