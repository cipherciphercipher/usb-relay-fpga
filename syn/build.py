"""Synthesis, place-and-route and timing for the ECP5-25F with the open-source flow.

    python syn/build.py [--speed 6] [--package CABGA256] [--seed 2] [--tag name]

Runs yosys (synth_ecp5), nextpnr-ecp5 and ecppack at below-normal priority and writes
everything to build/<tag>/.  Prints the clock results at the end.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RTL = ["rtl/ulpi_port.v", "rtl/fsls_repeater.v", "rtl/fsls_add.v","rtl/hs_channel.v", "rtl/relay_ctrl.v",
       "rtl/usb_parser.v", "rtl/hid_desc.v", "rtl/hid_add_input.v", "rtl/usb_relay_core.v",
       "rtl/usb_relay_top.v", "rtl/cynthion_top.v"]
EXTRA = []          # further RTL files are appended here as the design grows
CTRL_RTL = ["rtl/uart_link.v", "rtl/km_cmd.v", "rtl/curve_render.v", "rtl/app_stream.v",
            "rtl/ctrl_link.v"]
# PMOD A, Cynthion r1.4 (docs/CH343-LINK.md): ball, pull-up
CTRL_PINS = {"uart_tx": ("C9", False), "uart_rx": ("B9", True),
             "uart_rts_n": ("D11", False), "uart_cts_n": ("C12", True)}
BELOW_NORMAL = 0x00004000


def tool(name):
    """A YoWASP tool installed next to the running Python, or on the PATH."""
    exe = Path(sys.executable).parent / (f"yowasp-{name}" + (".exe" if os.name == "nt" else ""))
    return str(exe) if exe.exists() else (shutil.which(f"yowasp-{name}") or f"yowasp-{name}")


def run(cmd, log):
    with open(log, "w") as f:
        p = subprocess.Popen(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT,
                             creationflags=BELOW_NORMAL if sys.platform == "win32" else 0)
        rc = p.wait()
    if rc:
        print(f"FAILED: {' '.join(cmd[:2])} (see {log})")
        print("".join(open(log).readlines()[-25:]))
        sys.exit(rc)


# The builds with the control link fill most of the FPGA.  With the placer told to weigh
# timing more (the defaults are 10 and 2) the full build met 60 MHz on 12 of 13 seeds;
# with the defaults, on 4 of the 5 seeds tried.
CTRL_PNR = "--placer-heap-timingweight 25 --placer-heap-critexp 3"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--speed", default="6")
    ap.add_argument("--package", default="CABGA256")
    ap.add_argument("--seed", default="2",
                    help="place-and-route seed; 2 meets 60 MHz on all three Cynthion builds")
    ap.add_argument("--tag", default=None)
    ap.add_argument("--lpf", default="syn/relay.lpf")
    ap.add_argument("--top", default="usb_relay_top")
    ap.add_argument("--no-pack", action="store_true")
    ap.add_argument("--device", choices=["25k", "12k"], default="25k",
                    help="25k for an LFE5U-25F, 12k for an LFE5U-12F (same die, different "
                         "ID in the bit-stream: a bit-stream for one is refused by the other)")
    ap.add_argument("--phase", type=int, default=None,
                    help="override ULPI_CLK_PHASE (0..7, x 45 degrees of lag) on the top level")
    ap.add_argument("--cynthion", action="store_true",
                    help="build cynthion_top with syn/cynthion_r1_4.lpf")
    ap.add_argument("--ctrl", action="store_true",
                    help="with --cynthion: add the control link (CH343 serial module on "
                         "PMOD A, command decoder) so the relay can be told what to add")
    ap.add_argument("--stream", action="store_true",
                    help="with --ctrl: also the app0 lane (rtl/app_stream.v), which tells "
                         "the PC what passed and what was added")
    ap.add_argument("--no-medius", action="store_true",
                    help="with --ctrl: leave the Medius binary command format out of the "
                         "decoder (MAKCU text stays); not measurably smaller")
    ap.add_argument("--synth", default="", help="extra options for synth_ecp5")
    ap.add_argument("--pnr", default=None,
                    help="extra options for nextpnr-ecp5; default: none, and with --ctrl "
                         "the placer weights in CTRL_PNR")
    a = ap.parse_args()
    if a.no_medius and not a.ctrl:
        ap.error("--no-medius needs --ctrl (it is an option of the command decoder)")
    if a.stream and not a.ctrl:
        ap.error("--stream needs --ctrl (it shares the control link's serial port)")
    if a.ctrl and not a.cynthion:
        ap.error("--ctrl needs --cynthion (the serial pins are only known for that board)")

    if a.cynthion:
        a.top, a.lpf = "cynthion_top", "syn/cynthion_r1_4.lpf"
    if a.pnr is None:
        a.pnr = CTRL_PNR if a.ctrl else ""
    tag = a.tag or (f"cynthion_{a.device}_g{a.speed}" if a.cynthion else f"g{a.speed}_s{a.seed}")
    if a.ctrl and not a.tag:
        tag += "_ctrl"
    if a.phase is not None and not a.tag:
        tag += f"_p{a.phase}"
    out = ROOT / "build" / tag
    out.mkdir(parents=True, exist_ok=True)
    rel = out.relative_to(ROOT).as_posix()
    files = [f for f in RTL + EXTRA if (ROOT / f).exists()]
    define = ""
    if a.ctrl:
        files = CTRL_RTL + files
        define = ("-DCTRL_UART " + ("-DAPP_STREAM " if a.stream else "")
                  + ("-DNO_MEDIUS " if a.no_medius else ""))
        lpf = (ROOT / a.lpf).read_text()
        lpf += "# control link: CH343 serial module on PMOD A (syn/build.py --ctrl)\n"
        for name, (site, pull) in CTRL_PINS.items():
            lpf += (f'LOCATE COMP "{name}" SITE "{site}";\n'
                    f'IOBUF PORT "{name}" IO_TYPE=LVCMOS33{" PULLMODE=UP" if pull else ""};\n')
        (out / "pins.lpf").write_text(lpf)
        a.lpf = f"{rel}/pins.lpf"

    ys = "; ".join([f"read_verilog {define}{f}" for f in files] +
                   ([f"chparam -set ULPI_CLK_PHASE {a.phase} {a.top}"] if a.phase is not None else []) +
                   [f"synth_ecp5 {a.synth} -top {a.top} -json {rel}/relay.json",
                    f"tee -o {rel}/stat.txt stat"])
    run([tool("yosys"), "-p", ys], out / "yosys.log")

    run([tool("nextpnr-ecp5"), f"--{a.device}", "--package", a.package, "--speed", a.speed,
         "--json", f"{rel}/relay.json", "--lpf", a.lpf, "--lpf-allow-unconstrained",
         "--textcfg", f"{rel}/relay.config", "--report", f"{rel}/report.json",
         "--seed", a.seed, "--timing-allow-fail"] + a.pnr.split(), out / "nextpnr.log")

    if not a.no_pack:
        run([tool("ecppack"), "--compress", f"{rel}/relay.config", f"{rel}/relay.bit"],
            out / "ecppack.log")

    rep = json.loads((out / "report.json").read_text())
    print(f"== {tag}: {a.top}, {a.device}, speed grade {a.speed}, package {a.package}, seed {a.seed}")
    ok = True
    for clk, v in sorted(rep["fmax"].items()):
        margin = v["achieved"] - v["constraint"]
        good = margin >= 0
        ok &= good
        print(f"  {clk:40s} needs {v['constraint']:7.2f} MHz  achieved {v['achieved']:7.2f} MHz  "
              f"{'PASS' if good else 'FAIL'}  ({margin:+.1f} MHz, {100 * margin / v['constraint']:+.0f} %)")
    util = rep.get("utilization", {})
    for k in ("TRELLIS_COMB", "TRELLIS_FF", "TRELLIS_IO", "EHXPLLL", "DP16KD", "TRELLIS_RAMW"):
        if k in util:
            print(f"  {k:14s} {util[k]['used']:6d} / {util[k]['available']}")
    log = (out / "nextpnr.log").read_text(errors="replace")
    for line in re.findall(r"^Warning: .*$", log, re.M)[:12]:
        print("  " + line)
    print("TIMING MET" if ok else "TIMING NOT MET")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
