"""The PC apps (apps/, Rust) against the FPGA stand-in (sim/app_bridge.py).

Builds app0 and app1, starts the stand-in on two free TCP ports and runs the programs as
a user would.  Skipped when the Rust toolchain is not installed.

What this shows: the apps keep in sync, record, train, play strokes and check delivery
correctly against a stand-in that follows the FPGA's rules.  It says nothing about the
FPGA itself; the stand-in is plain Python.
"""

import csv
import os
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
APPS = ROOT / "apps"


def find_cargo():
    c = shutil.which("cargo")
    if c:
        return c
    home = Path.home() / ".cargo" / "bin" / ("cargo.exe" if os.name == "nt" else "cargo")
    return str(home) if home.exists() else None


CARGO = find_cargo()
pytestmark = [pytest.mark.skipif(CARGO is None, reason="Rust toolchain (cargo) not installed"),
              pytest.mark.slow]


@pytest.fixture(scope="module")
def bins():
    r = subprocess.run([CARGO, "build", "--release", "--offline"], cwd=APPS, capture_output=True,
                       text=True)
    assert r.returncode == 0, r.stderr[-3000:]
    ext = ".exe" if os.name == "nt" else ""
    out = APPS / "target" / "release"
    return str(out / f"app0{ext}"), str(out / f"app1{ext}")


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Bridge:
    def __init__(self, *extra):
        self.p0, self.p1 = free_port(), free_port()
        self.extra = extra

    def __enter__(self):
        self.proc = subprocess.Popen(
            [sys.executable, str(ROOT / "sim" / "app_bridge.py"), "--port0", str(self.p0),
             "--port1", str(self.p1), *self.extra], stdout=subprocess.PIPE, text=True)
        assert "bridge ready" in self.proc.stdout.readline()
        return self

    def __exit__(self, *exc):
        self.proc.kill()
        self.proc.wait()

    def link0(self):
        return ["--link", f"tcp:127.0.0.1:{self.p0}"]

    def link1(self):
        return ["--link", f"tcp:127.0.0.1:{self.p1}"]


def run(exe, *args, ok=(0,), timeout=120):
    r = subprocess.run([exe, *map(str, args)], capture_output=True, text=True, timeout=timeout)
    assert r.returncode in ok, (args, r.returncode, r.stdout[-2000:], r.stderr[-2000:])
    return r


def rows(path):
    with open(path, newline="") as f:
        return [{k: int(v) for k, v in r.items()} for r in csv.DictReader(f)]


def test_status_and_settings_stay_in_sync(bins):
    app0, app1 = bins
    with Bridge("--no-hand") as b:
        out = run(app0, *b.link0(), "status").stdout
        assert "in sync" in out and "NOT in sync" not in out
        assert "mouse" in out and "0/8 8/16 24/16 40/8" in out
        # a change of a setting makes the FPGA start a new generation; app0 fetches
        # everything again and sees its own change
        out = run(app0, *b.link0(), "set", "max_step", 50).stdout
        assert "max_step=50" in out and "resynced" in out
        assert "max_step=50" in run(app0, *b.link0(), "config").stdout
        assert run(app1, *b.link1(), "version").stdout.strip() == "km.MAKCU"
    # nothing listening: a clear error, not a hang
    r = run(app0, "--link", f"tcp:127.0.0.1:{free_port()}", "status", ok=(1,))
    assert "cannot open" in r.stderr


def test_idle_mouse_added_movement_arrives_in_made_reports(bins, tmp_path):
    app0, app1 = bins
    rec = tmp_path / "idle.csv"
    with Bridge("--no-hand") as b:
        p = subprocess.Popen([app0, *b.link0(), "record", str(rec), "--secs", "3"],
                             stdout=subprocess.PIPE, text=True)
        time.sleep(0.8)
        run(app1, *b.link1(), "move", 30, -20)
        run(app1, *b.link1(), "move", 200, 100, "--ms", 400)       # spread over 0.4 s
        assert p.wait(timeout=30) == 0
    r = rows(rec)
    assert r and all(x["synth"] == 1 for x in r)                   # the mouse never moved
    assert (sum(x["add_dx"] for x in r), sum(x["add_dy"] for x in r)) == (230, 80)
    assert (sum(x["dx"] for x in r), sum(x["dy"] for x in r)) == (230, 80)
    # the plain move is one report; the spread move is many small ones over about 0.4 s
    assert (r[0]["add_dx"], r[0]["add_dy"]) == (30, -20)
    spread = r[1:]
    assert len(spread) > 150 and max(abs(x["add_dx"]) for x in spread) <= 2
    assert 350_000 <= spread[-1]["t_us"] - spread[0]["t_us"] <= 450_000


def test_record_train_play_and_check(bins, tmp_path, record):
    """The whole loop: record the hand, learn from it, play strokes made from what was
    learned while the hand keeps moving, then check that everything sent arrived."""
    app0, app1 = bins
    train, model, test, sent = (tmp_path / n for n in ("train.csv", "hand.model", "test.csv", "sent.csv"))
    with Bridge("--seed", "3") as b:
        out = run(app0, *b.link0(), "record", train, "--secs", 10).stdout
        assert "0 bad frames" in out
        out = run(app0, *b.link0(), "train", train, model).stdout
        assert "strokes" in out
        p = subprocess.Popen([app0, *b.link0(), "record", str(test), "--secs", "14"],
                             stdout=subprocess.PIPE, text=True)
        time.sleep(0.8)
        out = run(app1, *b.link1(), "run", "--model", model, "--count", 8, "--seed", 5,
                  "--log", sent).stdout
        assert p.wait(timeout=60) == 0
        chk = run(app1, "check", test, "--log", sent).stdout
    assert "delivery: exact" in chk, chk
    assert "8 strokes" in out
    # the log, the recording and the targets agree
    s = rows(sent)
    r = rows(test)
    total = (sum(x["dx"] for x in s), sum(x["dy"] for x in s))
    assert f"total ({total[0]}, {total[1]})" in out
    assert (sum(x["add_dx"] for x in r), sum(x["add_dy"] for x in r)) == total
    assert any(x["synth"] for x in r) and any(x["add_dx"] == 0 and x["dx"] for x in r)
    record(apps_strokes=8, apps_reports=len(r), apps_check=chk.strip().splitlines()[-1])


@pytest.mark.parametrize("fault", ["--lose", "--twice"])
def test_check_finds_lost_and_doubled_movement(bins, tmp_path, fault):
    app0, app1 = bins
    rec, sent, model = tmp_path / "rec.csv", tmp_path / "sent.csv", tmp_path / "m.model"
    model.write_text("strokes=9\ndur_a=60\ndur_b=30\ndur_sd=5\nttp_mean=0.45\nttp_sd=0.05\n"
                     "bow_mean=0.03\nbow_sd=0.02\njitter_sd=0.3\nwobble=0.1\n"
                     "peak_mean=0.45\npeak_sd=0.05\ndist_mu=5.5\ndist_sd=0.5\nprofile=" + " ".join(["0.03125"] * 32) + "\n")
    with Bridge("--no-hand", fault, "7") as b:
        p = subprocess.Popen([app0, *b.link0(), "record", str(rec), "--secs", "5"],
                             stdout=subprocess.PIPE, text=True)
        time.sleep(0.8)
        run(app1, *b.link1(), "run", "--model", model, "--count", 3, "--seed", 2, "--log", sent)
        assert p.wait(timeout=30) == 0
    r = run(app1, "check", rec, "--log", sent, ok=(2,))
    assert "NOT exact" in r.stdout
