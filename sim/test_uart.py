"""Tests for rtl/uart_link.v, the CH343 serial link (simulation only).

The PC side is modelled as the CH343's UART: bytes at a chosen baud rate (with rate error),
RTS-paced sending, bad stop bits, breaks and glitches.  The FPGA side is the byte stream the
command parser will use.
"""

import random

import pytest

from uart_sim import CLK_HZ, MAKCU_4M, UartDut, decode, makcu_frame

HOLD = 20000        # frame-hold timeout for the tests (> one byte at 115200)


def dut(**p):
    return UartDut({"HOLD_TIMEOUT": HOLD, **p})


def test_echo_every_byte_value_at_4m(record):
    d = dut()
    d.baud(4_000_000)
    assert d.get("cur_baud") == 4_000_000
    d.echo = True
    data = bytes(range(256))
    d.line.queue(data, 4_000_000)
    d.run_until_quiet(100_000)
    sent, _ = d.sent_bytes(4_000_000)
    assert bytes(d.received) == data
    assert sent == data
    assert d.events["err_frame"] == d.events["err_overrun"] == 0
    record(bytes=len(data), baud=4_000_000)


def test_default_rate_is_115200_without_drift(record):
    d = dut()
    assert d.get("cur_baud") == 115200
    d.to_send = bytearray(b"\x55")      # 0 1 0 1 ... : an edge on every bit
    d.run_until_quiet(20_000)
    edges = d.tx_edges[1:]
    t0 = edges[0][0]
    bt = CLK_HZ / 115200
    worst = max(abs((c - t0) - k * bt) for k, (c, _) in enumerate(edges))
    assert len(edges) == 10             # start .. bit 7, then the stop bit's rising edge
    assert worst <= 1.0
    record(edge_error_clocks=round(worst, 2))


@pytest.mark.parametrize("baud,err", [(115200, 0.03), (115200, -0.03),
                                      (4_000_000, 0.03), (4_000_000, -0.03),
                                      (6_000_000, 0.02), (6_000_000, -0.02)])
def test_receive_with_rate_error(record, baud, err):
    d = dut()
    if baud != 115200:
        d.baud(baud)
    rng = random.Random(baud)
    n = 12 if baud == 115200 else 64
    data = bytes(rng.randrange(256) for _ in range(n))
    d.line.queue(data, baud, err)
    d.run_until_quiet(200_000)
    assert bytes(d.received) == data
    assert d.events["err_frame"] == 0
    record(baud=baud, rate_error=err)


def test_makcu_baud_switch(record):
    d = dut()
    d.echo = True
    d.line.queue(MAKCU_4M, 115200)
    d.line.idle(3000)
    cmd = b"km.move(10,-3)\r\n"
    d.line.queue(cmd, 4_000_000)
    d.run_until_quiet(200_000)
    assert d.get("cur_baud") == 4_000_000
    assert d.events["baud_changed"] == 1
    assert bytes(d.received) == cmd             # the frame itself is not passed on
    sent, _ = d.sent_bytes(4_000_000)
    assert sent == cmd
    record(new_baud=4_000_000)


def test_makcu_frame_at_other_rates():
    d = dut()
    d.line.queue(makcu_frame(1_000_000), 115200)
    d.line.idle(3000)
    d.line.queue(makcu_frame(2_000_000), 1_000_000)
    d.line.idle(3000)
    d.line.queue(b"ok", 2_000_000)
    d.run_until_quiet(200_000)
    assert d.get("cur_baud") == 2_000_000
    assert bytes(d.received) == b"ok"


@pytest.mark.parametrize("data,expect", [
    (b"\xde\xad\x05A", b"\xde\xad\x05A"),           # stops matching: passed on in order
    (b"\xde" + MAKCU_4M, b"\xde"),                  # a frame right after a stray DE
    (b"\xde\xad\x05\x00\xa5\x10", b"\xde\xad\x05\x00\xa5\x10"),   # cut short: timeout
    (b"\xde\xad", b"\xde\xad"),                     # cut short: timeout
    (b"km.echo(1)\r\n", b"km.echo(1)\r\n"),
])
def test_bytes_that_only_look_like_a_frame(data, expect):
    d = dut()
    d.line.queue(data, 115200)
    d.run_until_quiet(400_000, tail=HOLD + 100)
    assert bytes(d.received) == expect
    assert d.get("cur_baud") == (4_000_000 if MAKCU_4M in data else 115200)


def test_refused_rates_keep_the_old_one(record):
    d = dut()
    d.line.queue(makcu_frame(10_000_000), 115200)   # 6 clocks per bit: too fast
    d.line.queue(makcu_frame(0), 115200)
    d.line.queue(makcu_frame(500), 115200)          # 120000 clocks per bit: too slow
    d.line.queue(b"still", 115200)
    d.run_until_quiet(800_000)
    assert d.events["baud_err"] == 3
    assert d.events["baud_changed"] == 0
    assert d.get("cur_baud") == 115200
    assert bytes(d.received) == b"still"
    record(refused=3)


def test_baud_set_and_reset_from_the_design():
    d = dut()
    d.baud(1_000_000)
    assert d.get("cur_baud") == 1_000_000
    d.to_send = bytearray(b"fast")
    d.run_until_quiet(50_000)
    assert decode(d.tx_edges, 1_000_000, d.now)[0] == b"fast"
    d.set("baud_reset", 1)
    d.run(2)
    assert d.get("cur_baud") == 115200
    mark = len(d.tx_edges)
    d.to_send = bytearray(b"slow")
    d.run_until_quiet(100_000)
    assert decode([(0, 1)] + d.tx_edges[mark:], 115200, d.now)[0] == b"slow"


def test_overrun_without_flow_control(record):
    d = dut()
    d.baud(4_000_000)
    d.rx_ready = 0
    data = bytes(random.Random(1).randrange(256) for _ in range(70))
    d.line.queue(data, 4_000_000)
    d.run_until_quiet(50_000)
    assert d.get("cnt_overrun") == 6
    assert d.events["err_overrun"] == 6
    d.rx_ready = 1
    d.run(200)
    assert bytes(d.received) == data[:64]       # the first 64 are kept, intact
    record(fifo=64, dropped=6)


def test_rts_flow_control_loses_nothing(record):
    d = dut()
    d.baud(4_000_000)
    d.set("cfg_flow", 1)
    d.line.obey_rts = True
    d.rts_lag(2 * 150)              # the CH343 notices rts_n two bytes late
    d.rx_ready = 0
    data = bytes(random.Random(2).randrange(256) for _ in range(200))
    d.line.queue(data, 4_000_000)
    d.run(30_000)
    assert d.get("uart_rts_n") == 1
    assert d.get("cnt_overrun") == 0
    peak = d.max_rx_level
    d.rx_ready = 1
    d.run_until_quiet(100_000)
    assert bytes(d.received) == data
    assert d.get("cnt_overrun") == 0
    record(bytes=len(data), peak_fifo_level=peak)


def test_cts_holds_the_transmitter():
    d = dut()
    d.baud(4_000_000)
    d.set("cfg_flow", 1)
    d.set("uart_cts_n", 1)
    d.run(3)                                    # through the input synchroniser
    d.to_send = bytearray(b"abc")
    d.run(2000)
    assert len(d.tx_edges) == 1                 # nothing sent
    d.set("uart_cts_n", 0)
    d.run(20)                                   # 'a' starts
    d.set("uart_cts_n", 1)
    d.run(2000)
    assert decode(d.tx_edges, 4_000_000, d.now)[0] == b"a"    # 'a' finished, no more
    d.set("uart_cts_n", 0)
    d.run_until_quiet(20_000)
    assert decode(d.tx_edges, 4_000_000, d.now)[0] == b"abc"


def test_framing_error_and_break(record):
    d = dut()
    d.baud(4_000_000)
    d.line.queue_bits([0, 1, 0, 1, 0, 1, 0, 1, 0, 0], 4_000_000)   # stop bit low
    d.line.idle(100)
    d.line.queue(b"A", 4_000_000)
    d.line.queue_bits([0] * 30, 4_000_000)                          # break
    d.line.idle(100)
    d.line.queue(b"B", 4_000_000)
    d.run_until_quiet(20_000)
    assert bytes(d.received) == b"AB"
    assert d.get("cnt_frame") == 2
    record(frame_errors=2)


def test_glitch_is_not_a_start_bit():
    d = dut()
    d.line.pulse_low(3)
    d.line.idle(2000)
    d.line.queue(b"x", 115200)
    d.run_until_quiet(50_000)
    assert bytes(d.received) == b"x"
    assert d.get("cnt_frame") == 0


def test_transmit_back_pressure(record):
    d = dut()
    d.baud(4_000_000)
    data = bytes(random.Random(3).randrange(256) for _ in range(200))
    d.to_send = bytearray(data)
    stalls = 0
    while d.to_send:
        if not d.get("tx_ready"):
            stalls += 1
        d.step()
    d.run_until_quiet(50_000)
    sent, starts = d.sent_bytes(4_000_000)
    assert sent == data
    assert stalls > 0
    gaps = [b - a for a, b in zip(starts, starts[1:])]
    assert max(gaps) <= 151                     # back to back: 10 bits of 15 clocks
    record(bytes=len(data), stall_clocks=stalls)
