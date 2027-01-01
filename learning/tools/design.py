"""All constants at once: a random design in mirrored pairs, and the slope of the loss along each constant.

    python learning/tools/design.py run DIR OUT.jsonl --params "PALM_GAIN=2600,STEP_Q=4" --pairs 20 [--motions 280] [--on SETS]
    python learning/tools/design.py read OUT.jsonl

Every sample multiplies all constants by exp(+-0.3) at random; its mirror image multiplies them by the inverse, on the same motions and draws, and every pair
gets new random motions (or --on). Half the difference of a pair, projected on each constant, estimates all slopes together, for which single tests
would need many times the runs. NAME=VALUE: the present value; K[3]=1 stands for a factor on gain 3 of plan.c (through its macro GM).
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import lab

SIZE = .3


def define(names, values):
    gains = "".join(f"{n}*={v:.5g};" for n, v in zip(names, values) if "[" in n)
    return " ".join([f"{n}={v:.5g}" for n, v in zip(names, values) if "[" not in n] + ([f"GM={gains}"] if gains else []))


def run(a):
    names, values = zip(*(x.split("=") for x in a.params.split(",")))
    values, where = np.array(values, float), lab.machine()
    program, count = where.ship(a.dir), lab.workers(where)
    begin = len(a.out.read_text().splitlines()) if a.out.exists() else 0
    for i in range(begin, a.pairs):
        signs = np.random.default_rng(1000 + i).choice([-1, 1], len(names))
        on = a.on or f"bonesrand:{20000 + i}-{a.motions}"
        up, down = (lab.bench(where, program, on, str(1 + i), a.conditions, count, define(names, values * np.exp(s * SIZE * signs))) for s in (1, -1))
        lab.append(a.out, dict(names=names, signs=signs.tolist(), runs=len(up), half=lab.paired(down, up)[0] / 2))
        print(f"pair {i + 1} of {a.pairs}", flush=True)


def read(a):
    rows = [json.loads(line) for line in a.out.read_text().splitlines()]
    signs, half = np.array([r["signs"] for r in rows], float), np.array([r["half"] for r in rows])
    slope, error = signs.T @ half / len(rows) / SIZE, half.std(ddof=1) / len(rows) ** .5 / SIZE
    print(f"{len(rows)} pairs of {rows[0]['runs']} runs; change of the loss if a constant grows by a factor e, standard error {error:.4f}")
    for j in np.argsort(-np.abs(slope)):
        print(f"  {rows[0]['names'][j]:14s} {slope[j]:+.4f}  t {slope[j] / error:+.1f}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest="what", required=True)
    q = s.add_parser("run")
    q.add_argument("dir", type=Path)
    q.add_argument("out", type=Path)
    q.add_argument("--params", required=True)
    q.add_argument("--pairs", type=int, default=20)
    q.add_argument("--motions", type=int, default=280)
    q.add_argument("--on")
    q.add_argument("--conditions", default="train,hard")
    s.add_parser("read").add_argument("out", type=Path)
    a = p.parse_args()
    run(a) if a.what == "run" else read(a)


if __name__ == "__main__":
    main()
