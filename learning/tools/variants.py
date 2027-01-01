"""Several settings of one program, each paired against the first on the same motions and draws.

    python learning/tools/variants.py DIR --on SETS "" "PALM_GAIN=900" "PALM_GAIN=900 STEP_Q=3" [--seeds 0-1] [--conditions train,hard]

Each argument is a list of macros of the C code (-DNAME=VALUE); "" is the program as it is. A whole table is compared with one run of the baseline
and shares its luck, so confirm what looks good on other motions and seeds.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import lab


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("dir", type=Path)
    p.add_argument("variants", nargs="+")
    p.add_argument("--on", required=True)
    p.add_argument("--seeds", default="0-1")
    p.add_argument("--conditions", default="train,hard")
    a = p.parse_args()
    where = lab.machine()
    program, count, first = where.ship(a.dir), lab.workers(where), None
    for v in a.variants:
        rows = lab.bench(where, program, a.on, a.seeds, a.conditions, count, v)
        first = first or rows
        d, lo, hi, rescued, lost = lab.paired(first, rows)
        cells = (f"{c} {s['success']}/{s['of']} base {s['root_xy_cm']:.1f} palms {s['ee_global_cm']:.1f}" for c, s in lab.summary(rows).items())
        print(f"{v or '(as it is)':50s} {d:+.4f} [{lo:+.4f}, {hi:+.4f}] +{rescued} -{lost}", *cells, sep=" | ", flush=True)


if __name__ == "__main__":
    main()
