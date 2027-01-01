"""What each hidden disturbance costs: removes one at a time, in memory, and compares with all of them present.

    python learning/tools/ablate.py DIR --on SETS friction push start odometry [--condition train] [--seeds 0]

Tells what is worth working on before anything is built. Joined with +, several are removed together: friction+push. Names: see REMOVE.
"""
import argparse
import json
import multiprocessing as mp
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import lab

NOTHING = dict(bias_xy=0., bias_yaw=0., bias_tilt=0., height=(0., 0.), walk_xy=0., walk_yaw=0., walk_z=0., step=(0., 0.), white=(0., 0.), age=(0, 0))
REMOVE = dict(  # name: what is set in cbwbt/randomize.py (base), gtrack/randomize.py (own) or in the drawn run
    friction=dict(base=dict(FRICTION=(1., 1.))), drag=dict(base=dict(DRAG=(0., 0.))), slope=dict(base=dict(SLOPE=0.)), mount=dict(base=dict(MOUNT=0.)),
    imu=dict(base=dict(GYRO=0., ACCEL=0.)), encoder=dict(base=dict(ENCODER=0.)), centre=dict(base=dict(COM=np.zeros(3))), start=dict(run=dict(start=False)),
    drives=dict(base=dict(MOTOR=(1., 1.)), own=dict(GAIN=(1., 1.))), masses=dict(base=dict(MASS=0.), own=dict(LINK=(1., 1.))), payload=dict(own=dict(PAYLOAD=0.)),
    push=dict(run=dict(pushes=[])), delay=dict(run=dict(latency=0, jitter=0)), age=dict(run=dict(age=0)), lost=dict(run=dict(lost=0.)), odometry=dict(noise=NOTHING))
_w = {}


def _init(program, names):
    from cbwbt import evaluate, plant, randomize as base
    from gtrack import odometry, randomize as own
    drawn, run = own.draw, {}
    for name in names:
        for module, part in ((base, "base"), (own, "own")):
            for k, v in REMOVE[name].get(part, {}).items():
                setattr(module, k, v)
        run.update(REMOVE[name].get("run", {}))
        if "noise" in REMOVE[name]:
            run["noise"] = odometry.Noise(**NOTHING)

    def draw(*args):
        r = drawn(*args)
        r.__dict__.update(run)
        return r
    own.draw = draw
    _w.update(model=plant.build(), controller=evaluate.load_controller(program)(plant.build()))


def _run(job):
    from gtrack import bench, clips, episode
    (path, group), seed, condition = job
    r = episode.run(_w["controller"], _w["model"], clips.load(path), path, seed, condition)
    return dict(r, set=group, loss=bench.loss(r))


def simulate(program, names, on, seeds, condition):
    """On the machine that simulates: prints the rows as JSON."""
    from gtrack.bench import clip_list, spans
    jobs = [(c, s, condition) for s in spans(seeds) for c in clip_list(on)]
    with mp.get_context("spawn").Pool(int(os.environ.get("LAB_WORKERS") or os.cpu_count()), _init, (program, [n for n in names.split("+") if n])) as pool:
        print(json.dumps(pool.map(_run, jobs, chunksize=1)))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("dir", type=Path)
    p.add_argument("removed", nargs="+")
    p.add_argument("--on", required=True)
    p.add_argument("--seeds", default="0")
    p.add_argument("--condition", default="train")
    a = p.parse_args()
    unknown = {n for r in a.removed for n in r.split("+")} - REMOVE.keys()
    if unknown:
        p.error(f"unknown: {', '.join(sorted(unknown))}; known: {', '.join(REMOVE)}")
    where, first = lab.machine(), None
    program = where.ship(a.dir)
    for names in ["", *a.removed]:
        rows = json.loads(where.python("learning/tools/ablate.py", "--simulate", program, names, a.on, a.seeds, a.condition))
        first = first or rows
        d, lo, hi, rescued, lost = lab.paired(first, rows)
        ok = [r for r in rows if r["success"]]
        print(f"without {names or 'nothing':24s} finished {len(ok)}/{len(rows)}  base {lab.mean([r['root_xy_cm'] for r in ok]):.1f} cm  loss {d:+.4f} [{lo:+.4f}, {hi:+.4f}]"
              f" +{rescued} -{lost}", flush=True)


if __name__ == "__main__":
    simulate(*sys.argv[2:]) if sys.argv[1:2] == ["--simulate"] else main()
