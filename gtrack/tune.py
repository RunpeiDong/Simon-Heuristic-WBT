"""Cross-entropy search over constants that the C code takes as macros (-DNAME=value). One line of JSON per generation.

    python -m gtrack.tune CONTROLLER --params "PALM_GAIN=200:900,ODOM_YAW=.03:.3" --on SETS [--generations 5 --population 20]

NAME=LOW:HIGH[:START]. The first member of every generation is the centre, so the printed loss of the centre is a fair comparison with the start
on these motions. Confirm the result on motions and seeds that the search did not use.
"""
import argparse
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from .clips import HOME


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("controller")
    p.add_argument("--params", required=True)
    p.add_argument("--on", required=True)
    p.add_argument("--seeds", default="0")
    p.add_argument("--conditions", default="train")
    p.add_argument("--generations", type=int, default=5)
    p.add_argument("--population", type=int, default=20)
    p.add_argument("--workers", type=int, default=os.cpu_count())
    p.add_argument("--define", default="", help="further macros, the same for all: \"A=1 B=2\"")
    a = p.parse_args()
    names, boxes = zip(*(x.split("=") for x in a.params.split(",")))
    boxes = [[float(v) for v in b.split(":")] for b in boxes]
    lo, hi = np.array([b[:2] for b in boxes]).T
    centre = np.array([b[2] if len(b) == 3 else sum(b) / 2 for b in boxes])
    spread, rng, parallel = (hi - lo) / 4, np.random.default_rng(0), max(1, min(8, a.workers // 4))

    def score(x):
        flags = " ".join([os.environ.get("CBWBT_TRIAL", "")] + [f"-D{d}" for d in [*(f"{n}={v:.6g}" for n, v in zip(names, x)), *a.define.split()]])
        r = subprocess.run([sys.executable, "-m", "gtrack.bench", a.controller, "--on", a.on, "--seeds", a.seeds, "--conditions", a.conditions,
                            "--workers", str(max(1, a.workers // parallel))], env=dict(os.environ, CBWBT_TRIAL=flags), cwd=HOME, capture_output=True, text=True)
        rows = json.loads(r.stdout)["rows"] if r.returncode == 0 else []
        return (float(np.mean([q["loss"] for q in rows])), sum(q["success"] for q in rows), len(rows)) if rows else (9., 0, 0)

    named, start = lambda x: dict(zip(names, np.round(x, 5).tolist())), None
    for g in range(a.generations):
        members = np.clip(centre + spread * rng.normal(size=(a.population, len(names))), lo, hi)
        members[0] = centre
        with ThreadPoolExecutor(parallel) as pool:
            scores = list(pool.map(score, members))
        order, start = np.argsort([s[0] for s in scores]), start or scores[0]
        elite = members[order[:max(4, a.population // 4)]]
        print(json.dumps(dict(generation=g, centre=named(centre), centre_loss=round(scores[0][0], 4), centre_success=f"{scores[0][1]}/{scores[0][2]}",
                              start_loss=round(start[0], 4), best_loss=round(scores[order[0]][0], 4), best=named(members[order[0]]))), flush=True)
        centre, spread = .3 * centre + .7 * elite.mean(0), np.maximum(.3 * spread + .7 * elite.std(0), (hi - lo) / 60)
    s = score(centre)
    print(json.dumps(dict(final=named(centre), loss=round(s[0], 4), success=f"{s[1]}/{s[2]}", start_loss=round(start[0], 4))))


if __name__ == "__main__":
    main()
