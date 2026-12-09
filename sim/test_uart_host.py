"""host/ch343_link.py against pyserial's loop:// port (no hardware)."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "host"))

import ch343_link                                   # noqa: E402
from uart_sim import MAKCU_4M, makcu_frame          # noqa: E402


def test_frame_matches_the_gateware_tests():
    assert ch343_link.makcu_frame(4_000_000) == MAKCU_4M
    for b in (115200, 1_000_000, 6_000_000):
        assert ch343_link.makcu_frame(b) == makcu_frame(b)


def test_echo_over_loopback():
    with ch343_link.open_port("loop://", timeout=0.2) as ser:
        ok, sent, got = ch343_link.echo_test(ser, 500)
    assert ok and got == sent


def test_switch_baud_sends_the_frame_then_changes_rate():
    with ch343_link.open_port("loop://", timeout=0.2) as ser:
        ser.write(b"")
        frame_seen = bytearray()
        orig_reset = ser.reset_input_buffer
        ser.reset_input_buffer = lambda: frame_seen.extend(ser.read(ser.in_waiting))
        ch343_link.switch_baud(ser, 4_000_000, settle=0)
        ser.reset_input_buffer = orig_reset
        assert bytes(frame_seen) == MAKCU_4M
        assert ser.baudrate == 4_000_000


def test_cli_dry_run(capsys):
    assert ch343_link.main(["echo", "--port", "loop://", "--count", "100"]) == 0
    assert "PASS" in capsys.readouterr().out
    assert ch343_link.main(["send", "--port", "loop://", "--wait", "0.1",
                            r"km.version()\r\n"]) == 0
    assert "km.version()\\r\\n" in capsys.readouterr().out
