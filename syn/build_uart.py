"""Place-and-route check for the CH343 serial link on a Cynthion r1.4.

    python syn/build_uart.py [--device 25k|12k] [--speed 6] [--seed 1] [--flow]

Builds syn/cynthion_uart_check.v (the relay, unchanged, plus rtl/uart_link.v on PMOD A
looping bytes back) with the same tools and settings as syn/build.py, and writes
everything to build/cynthion_uart_<device>_g<speed>/.  The pin file is
syn/cynthion_r1_4.lpf plus the four PMOD A lines below.
"""

import argparse
import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build import RTL, ROOT, run, tool      # noqa: E402

PMOD_A = {"uart_tx": "C9", "uart_rx": "B9", "uart_rts_n": "D11", "uart_cts_n": "C12"}
INPUTS = ("uart_rx", "uart_cts_n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", choices=["25k", "12k"], default="25k")
    ap.add_argument("--speed", default="6")
    ap.add_argument("--seed", default="1")
    ap.add_argument("--flow", action="store_true", help="build with RTS/CTS on")
    a = ap.parse_args()

    tag = f"cynthion_uart_{a.device}_g{a.speed}" + ("_flow" if a.flow else "")
    out = ROOT / "build" / tag
    out.mkdir(parents=True, exist_ok=True)
    rel = out.relative_to(ROOT).as_posix()

    lpf = (ROOT / "syn" / "cynthion_r1_4.lpf").read_text()
    lpf += "# CH343 serial link on PMOD A (syn/build_uart.py)\n"
    for name, site in PMOD_A.items():
        pull = " PULLMODE=UP" if name in INPUTS else ""
        lpf += f'LOCATE COMP "{name}" SITE "{site}";\nIOBUF PORT "{name}" IO_TYPE=LVCMOS33{pull};\n'
    (out / "pins.lpf").write_text(lpf)

    files = RTL + ["rtl/uart_link.v", "syn/cynthion_uart_check.v"]
    ys = "; ".join([f"read_verilog {f}" for f in files] +
                   ([f"chparam -set FLOW 1 cynthion_uart_check"] if a.flow else []) +
                   [f"synth_ecp5 -top cynthion_uart_check -json {rel}/relay.json",
                    f"tee -o {rel}/stat.txt stat"])
    run([tool("yosys"), "-p", ys], out / "yosys.log")
    run([tool("nextpnr-ecp5"), f"--{a.device}", "--package", "CABGA256", "--speed", a.speed,
         "--json", f"{rel}/relay.json", "--lpf", f"{rel}/pins.lpf",
         "--textcfg", f"{rel}/relay.config", "--report", f"{rel}/report.json",
         "--seed", a.seed, "--timing-allow-fail"], out / "nextpnr.log")
    run([tool("ecppack"), "--compress", f"{rel}/relay.config", f"{rel}/relay.bit"],
        out / "ecppack.log")

    rep = json.loads((out / "report.json").read_text())
    print(f"== {tag}: cynthion_uart_check, {a.device}, speed grade {a.speed}, seed {a.seed}")
    ok = True
    for clk, v in sorted(rep["fmax"].items()):
        margin = v["achieved"] - v["constraint"]
        ok &= margin >= 0
        print(f"  {clk:40s} needs {v['constraint']:7.2f} MHz  achieved {v['achieved']:7.2f} MHz  "
              f"{'PASS' if margin >= 0 else 'FAIL'}")
    for k in ("TRELLIS_COMB", "TRELLIS_FF", "TRELLIS_IO", "TRELLIS_RAMW", "DP16KD"):
        u = rep.get("utilization", {}).get(k)
        if u:
            print(f"  {k:14s} {u['used']:6d} / {u['available']}")
    log = (out / "nextpnr.log").read_text(errors="replace")
    warns = re.findall(r"^Warning: .*$", log, re.M)
    for line in warns[:12]:
        print("  " + line)
    print(f"  {len(warns)} nextpnr warnings")
    print("TIMING MET" if ok else "TIMING NOT MET")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
