"""All 129,514 standard motions of BONES-SEED, each once from its first frame, for one tracker.

    python -m gtrack.sweep KIND:FOLDER --out F.npy [--condition train] [--seconds 20] [--workers 64] [--share 1]
    python -m gtrack.sweep shifts                            once, before the first sweep: how far each clip has to be moved to stand on the floor

Output: one row per motion: number, steps, planned, failure (0 none, 1 fell, 2 away, 3 other), then episode.HEAD, loss. The file is written every
10,000 motions. --free: only a fall ends a run, not the distance from the reference (for comparisons with trackers that read no position).
"""
import argparse
import multiprocessing as mp
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
import mujoco
import numpy as np

from cbwbt import plant

from . import bench, clips, episode
from .trackers import make

COLUMNS = ["number", "steps", "planned", "failure", *episode.HEAD, "loss"]
_w = {}


def _shift(numbers):
    from .prepare import lowest
    model = plant.build()
    return [(n, float(np.clip(-np.quantile(lowest(clips.bones(n)[::3], model), .02), -.12, .12))) for n in numbers]


def _init(who, condition, steps, free):
    if free:
        episode.AWAY = episode.AWAY_LOW = 1e9
    _w.update(model=plant.build(), condition=condition, steps=steps)
    _w["controller"], _w["tracker"] = make(who)


def _run(n):
    try:
        ref = clips.load(f"bones_{n}", _w["model"])
        r = episode.run(_w["controller"], _w["model"], ref, f"bones_{n}", 0, _w["condition"], max_steps=_w["steps"], tracker=_w["tracker"])
        return [n, r["steps"], r["planned"], {None: 0, "fell": 1, "away": 2}.get(r["fail"], 3), *(r[h] for h in episode.HEAD), bench.loss(r)]
    except Exception as e:
        print(n, type(e).__name__, str(e)[:120], file=sys.stderr, flush=True)
        return [n, 0, 1, 3] + [np.nan] * len(episode.HEAD) + [1.]


def shifts(workers):
    count = len(clips.catalogue())
    with mp.get_context("spawn").Pool(workers) as pool:
        parts = pool.imap_unordered(_shift, [list(range(i, min(i + 60, count))) for i in range(0, count, 60)])
        got = dict(x for part in parts for x in part)
    np.save(clips.STORE / "shift.npy", np.array([got[i] for i in range(count)], np.float32))
    print("floor shifts of", count, "motions")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("who", metavar="KIND:FOLDER | shifts")
    p.add_argument("--out", type=Path)
    p.add_argument("--condition", default="train")
    p.add_argument("--seconds", type=float, default=20., help="longest run")
    p.add_argument("--workers", type=int, default=os.cpu_count())
    p.add_argument("--share", type=int, default=1, help="every N-th motion only")
    p.add_argument("--free", action="store_true")
    a = p.parse_args()
    if a.who == "shifts":
        return shifts(a.workers)
    if not a.out:
        p.error("--out is needed")
    begin, todo, out = time.time(), clips.standard()[::a.share], []
    make(a.who)  # compile once, before the workers start
    np.random.default_rng(0).shuffle(todo)
    with mp.get_context("spawn").Pool(a.workers, _init, (a.who, a.condition, int(50 * a.seconds), a.free)) as pool:
        for i, r in enumerate(pool.imap_unordered(_run, todo, chunksize=8), 1):
            out.append(r)
            if i % 10000 == 0 or i == len(todo):
                x = np.array(out)
                np.save(a.out, x)
                fail = x[:, 3]
                print(f"{i}/{len(todo)} finished {(fail == 0).mean():.4%} fell {(fail == 1).sum()} away {(fail == 2).sum()} other {(fail == 3).sum()}"
                      f" loss {x[:, -1].mean():.4f} {time.time() - begin:.0f} s", flush=True)


if __name__ == "__main__":
    main()
