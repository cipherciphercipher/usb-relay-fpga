"""Place-and-route the design several times (different seeds, both speed grades) and
tabulate the clock results.  Shows that timing is met by design, not by a lucky seed.

    python syn/sweep.py            # grade 6 seeds 1-4, grade 8 seed 1
"""

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RUNS = [("6", "1"), ("6", "2"), ("6", "3"), ("6", "4"), ("8", "1")]


def main():
    rows = []
    for grade, seed in RUNS:
        tag = f"sweep_g{grade}_s{seed}"
        subprocess.run([sys.executable, str(ROOT / "syn" / "build.py"), "--speed", grade, "--seed", seed,
                        "--tag", tag, "--lpf", "syn/trial_pins.lpf", "--no-pack"],
                       cwd=ROOT, stdout=subprocess.DEVNULL)
        rep = json.loads((ROOT / "build" / tag / "report.json").read_text())
        row = dict(grade=grade, seed=seed)
        for clk, v in rep["fmax"].items():
            row["fast" if "fast" in clk else "ulpi"] = (round(v["achieved"], 1), round(v["constraint"], 1))
        util = rep["utilization"]
        row["luts"] = util["TRELLIS_COMB"]["used"]
        row["ffs"] = util["TRELLIS_FF"]["used"]
        rows.append(row)
        print(row, flush=True)
    (ROOT / "build" / "sweep.json").write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
    main()
