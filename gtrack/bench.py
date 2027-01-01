"""Run a tracker on motions in parallel and write one JSON row per run.

    python -m gtrack.bench controller --on practice_lafan:0-40,valid_floor --seeds 0-1 --conditions train,hard [--workers 32] [--out F.json]

CONTROLLER: a controller folder, or KIND:FOLDER (gtrack/trackers.py).
SETS, comma separated, each with an optional range (practice_lafan:0-20 or practice_lafan:7):
    NAME               the motions listed in sets/NAME.txt, files data/clips/NAME/*.npz or, for lists of numbers, motions of BONES-SEED
    bonesrand:SEED-N   N motions drawn from the 129,514 standard ones of BONES-SEED, less the few that are in the test lists
    example            the motion in examples/, which needs no dataset
"""
import argparse
import json
import multiprocessing as mp
import os
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
HOME = Path(__file__).resolve().parents[1]
_w = {}


def loss(r):
    """1 for a failed run. A finished one costs up to 1 by its errors, 90 % of it in the WORLD frame: 0.4 palm position and 0.3 base position
    (0.3 m is full), 0.1 position of the 14 tracked bodies (0.3 m), 0.05 heading (20 deg), 0.05 palm orientation (30 deg), and 0.1 joint angles
    (15 deg), so that the motion still looks like the reference."""
    if not r["success"]:
        return 1.
    c = lambda x, full: min(x / full, 1.)
    return (.4 * c(r["ee_global_cm"], 30) + .3 * c(r["root_xy_cm"], 30) + .1 * c(r["body_global_cm"], 30) + .05 * c(r["yaw_deg"], 20)
            + .05 * c(r["ee_rot_deg"], 30) + .1 * c(r["joint_deg"], 15))


def spans(text):
    """"0-2,5" -> [0, 1, 2, 5]"""
    out = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        out += range(int(a), int(b or a) + 1)
    return out


def clip_list(on):
    """[(motion, set)] for a comma list of SETS."""
    out = []
    for part in on.split(","):
        name, _, span = part.partition(":")
        a, _, b = span.partition("-")
        if name == "example":
            out.append((str(HOME / "examples/example_g1.npz"), name))
        elif name == "bonesrand":
            import numpy as np
            from .clips import reserved, standard
            test = reserved("test")
            out += [(f"bones_{i}", name) for i in np.random.default_rng(int(a)).choice(standard(), int(b), replace=False) if i not in test]
        else:
            names = (HOME / "sets" / f"{name}.txt").read_text().split()
            if span:
                names = names[int(a):int(b)] if b else [names[int(a)]]
            out += [(f"bones_{x}" if x.isdigit() else str(HOME / "data/clips" / name / f"{x}.npz"), name) for x in names]
    return out


def motions(on):
    """`clip_list`, or a message that says what is missing."""
    found = clip_list(on)
    missing = [c for c, _ in found if c.endswith(".npz") and not Path(c).exists()]
    if missing:
        raise SystemExit(f"{len(missing)} of {len(found)} motions are not there, for example {missing[0]}: data/README.md says how to build them")
    return found


def _init(who):
    from cbwbt import plant
    from .trackers import make
    _w["model"] = plant.build()
    _w["controller"], _w["tracker"] = make(who)


def _run(job):
    from . import clips, episode
    path, group, seed, condition, realtime = job
    try:
        r = episode.run(_w["controller"], _w["model"], clips.load(path), path, seed, condition, realtime, tracker=_w["tracker"])
    except Exception as e:  # a crash is a failed run, reported as such
        nan = float("nan")
        r = dict(clip=Path(path).name, seed=seed, condition=condition, success=False, fail=f"crash {type(e).__name__}: {e}"[:200], steps=0, planned=1,
                 faults=0, ms50=0., ms_max=0., **{h: nan for h in episode.HEAD}, **{"end_" + h: nan for h in episode.HEAD[:5]})
    r["set"], r["loss"] = group, loss(r)
    return r


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("controller")
    p.add_argument("--on", required=True)
    p.add_argument("--seeds", default="0")
    p.add_argument("--conditions", default="train", help="comma list of train, hard, push, clean (gtrack/randomize.py)")
    p.add_argument("--workers", type=int, default=os.cpu_count())
    p.add_argument("--realtime", action="store_true", help="delay each command by the measured computing time; runs no longer repeat exactly")
    p.add_argument("--out", type=Path, help="write the rows here and print a summary; without it the JSON is printed")
    a = p.parse_args()
    who = a.controller if ":" in a.controller else f"program:{a.controller}"
    jobs = [(c, g, s, cond, a.realtime) for cond in a.conditions.split(",") for s in spans(a.seeds) for c, g in motions(a.on)]
    from .trackers import make
    make(who)  # compile once, before the workers start
    begin = time.time()
    with mp.get_context("spawn").Pool(min(a.workers, len(jobs)), _init, (who,)) as pool:
        rows = list(pool.imap_unordered(_run, jobs))
    rows.sort(key=lambda r: (r["condition"], r["set"], r["clip"], r["seed"]))
    text = json.dumps(dict(seconds=time.time() - begin, rows=rows))
    if not a.out:
        print(text)
        return
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(text)
    print("condition set                 finished   base   palms  14 bodies cm | heading  palm orientation  joints deg | loss")
    for key in sorted({(r["condition"], r["set"]) for r in rows}):
        q = [r for r in rows if (r["condition"], r["set"]) == key]
        ok = [r for r in q if r["success"]]
        mean = lambda k: sum(r[k] for r in ok) / max(len(ok), 1)
        print(f"{key[0]:9s} {key[1]:18s} {len(ok):4d}/{len(q):<4d} {mean('root_xy_cm'):6.1f} {mean('ee_global_cm'):7.1f} {mean('body_global_cm'):10.1f}    |"
              f" {mean('yaw_deg'):7.1f} {mean('ee_rot_deg'):17.1f} {mean('joint_deg'):7.1f}     | {sum(r['loss'] for r in q) / len(q):.4f}", *{r["fail"] for r in q if str(r["fail"]).startswith("crash")})


if __name__ == "__main__":
    main()
