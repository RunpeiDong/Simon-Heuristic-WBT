"""Builds the motion sets from the official downloads (data/README.md says how to get them).

    python -m gtrack.prepare bones --archive g1.tar.gz --tools heuristic-humanoid/G1-Boneseed-tracker/benchmark
        unpacks the G1 archive of BONES-SEED into the 50 Hz store data/bones, with the decoder and the checksums of heuristic-humanoid
    python -m gtrack.prepare clips [--lafan data/lafan1/g1] [--sets practice,valid]
        writes data/clips/SET/NAME.npz for every name in sets/SET.txt; sets whose source is missing are skipped
    python -m gtrack.prepare split --out FOLDER [--lafan data/lafan1/g1] [--seed N]
        draws new practice, validation and test lists by the same rules

One rule for every motion of the lists: at least 2 s long, no joint faster than 90 % of its motor's top speed for more than 1 % of the clip, no joint
more than 0.05 rad past its stop, soles at the floor (the clip is shifted by at most 12 cm so that its lowest 2 % of frames touch), and nothing
deeper than 4 cm in it. LAFAN1 is cut into windows of 10 s every 300 frames at 30 fps (NAME_f000300 starts at frame 300). Subject 5 of LAFAN1 is
the test subject, as in the benchmark of Xie, Wang, & Yue. BONES-SEED is split by kind of motion, so that no take, actor or mirror image of a test motion is in
the practice lists. The split is drawn by a seed before any controller runs.
"""
import argparse
import collections
import hashlib
import multiprocessing as mp
import os
import random
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

from cbwbt import plant

from . import clips, convert

HOME = clips.HOME
QUOTA = dict(test_floor=48, valid_floor=30, practice_floor=128, test_everyday=92, valid_everyday=60, practice_everyday=320, test_lafan=47,
             valid_lafan=40, practice_lafan=160, test_cartwheel=3)
FLOOR = re.compile(r"crawl|kneel|lying|all_four|on_ground|on_floor|_roll|laying|prone|supine|push_?up|sit_floor|floor")
AVOID = re.compile(r"chair|sofa|couch|bed|stair|ladder|wall|bench|car_|bike|climb|flip|stool|table_sit|sitting|vault|swim")  # needs an object
WINDOW = re.compile(r"(\w+_subject\d)_f(\d{6})")


def read_lafan(path):
    """A file of the LAFAN1 Retargeting Dataset as qpos at 50 Hz."""
    return convert.resample(*convert.read(path))


def lowest(q, model):
    """Height of the lowest contact point of the robot in each frame."""
    data, low = mujoco.MjData(model), np.empty(len(q))
    geoms = [g for g in range(1, model.ngeom) if model.geom_contype[g] or model.geom_conaffinity[g]]
    capsule = model.geom_type[geoms] == mujoco.mjtGeom.mjGEOM_CAPSULE
    for k in range(len(q)):
        data.qpos[:] = q[k]
        mujoco.mj_kinematics(model, data)
        half = np.where(capsule, np.abs(data.geom_xmat[geoms][:, 8]) * model.geom_size[geoms, 1], 0)
        low[k] = (data.geom_xpos[geoms, 2] - half - model.geom_size[geoms, 0]).min()
    return low


def fit(q, model):
    """(qpos on the floor at the origin, "ok"), or (None, the reason why no G1 can follow it)."""
    if len(q) < 101:
        return None, "short"
    low = lowest(q, model)
    shift = -np.quantile(low, .02)
    speed = np.abs(np.gradient(q[:, 7:], .02, axis=0)) / plant.SPEED
    lo, hi = model.jnt_range[1:].T
    if (speed.max(1) > .9).mean() > .01:
        return None, "speed"
    if np.maximum(q[:, 7:] - hi, lo - q[:, 7:]).max() > .05:
        return None, "range"
    if abs(shift) > .12:
        return None, "height"
    if low.min() + shift < -.04:
        return None, "depth"
    q = q.copy()
    q[:, 2] += shift
    q[:, :2] -= q[0, :2]
    return q, "ok"


_numbers = {}


def source(name, lafan):
    """At most 10 s of qpos at 50 Hz for a name of the lists, before `fit`."""
    window = WINDOW.fullmatch(name)
    if window:
        start = int(window[2]) * 5 // 3
        return read_lafan(Path(lafan) / f"{window[1]}.csv")[start:start + 501]
    if not _numbers:
        _numbers.update({Path(r[5]).stem: int(r[0]) for r in clips.catalogue()})
    return clips.bones(_numbers[name], raw=True)[:501]


def _build(job):
    name, lafan, target = job
    model = plant.build()
    q, why = fit(source(name, lafan), model)
    if why == "ok" and target:
        clips.save(target, q, model)
    return name, why


def pool_map(jobs, workers):
    with mp.get_context("spawn").Pool(workers) as pool:
        return pool.map(_build, jobs, chunksize=4)


def build_clips(a):
    for kind in sorted(QUOTA):
        if kind.split("_")[0] not in a.sets.split(","):
            continue
        names = (HOME / "sets" / f"{kind}.txt").read_text().split()
        if not (a.lafan.is_dir() if "lafan" in kind else (clips.STORE / "qpos.f32").exists()):
            print(f"{kind:18s} skipped: its source is not there")
            continue
        folder = HOME / "data/clips" / kind
        folder.mkdir(parents=True, exist_ok=True)
        done = pool_map([(n, str(a.lafan), str(folder / f"{n}.npz")) for n in names], a.workers)
        bad = [x for x in done if x[1] != "ok"]
        print(f"{kind:18s} {len(done) - len(bad)} clips", f"NOT BUILT: {bad}" if bad else "", flush=True)


def build_store(a):
    sys.path.insert(0, str(a.tools.resolve()))
    from motions import Catalog
    clips.STORE.parent.mkdir(parents=True, exist_ok=True)
    Catalog(a.archive, clips.STORE, a.workers)
    from .sweep import shifts
    shifts(a.workers)


def draw(names, lafan, seed):
    """Candidates of every list, about twice as many as needed: {list: names}."""
    rng, kinds = random.Random(seed), collections.defaultdict(list)
    for n in names:
        m = re.match(r"(.+?)(?:_\d+)?__A\d+(_M)?$", n)
        if m:
            kinds[re.sub(r"_(R|L)$", "", m[1]).lower()].append(n)
    usable = sorted(k for k in kinds if not AVOID.search(k))
    floor, day = [k for k in usable if FLOOR.search(k)], [k for k in usable if not FLOOR.search(k)]
    rng.shuffle(floor)
    rng.shuffle(day)
    pick = lambda some, per: [n for k in some for n in rng.sample(sorted(kinds[k]), min(per, len(kinds[k])))]
    need = lambda some, count: pick(some, -(-count * 2 // len(some)))
    a, b = len(floor) * 2 // 5, len(floor) * 3 // 5
    sets = dict(test_floor=need(floor[:a], 48), valid_floor=need(floor[a:b], 30), practice_floor=need(floor[b:], 128),
                test_everyday=pick(day[:184], 1), valid_everyday=pick(day[184:304], 1), practice_everyday=pick(day[304:944], 1))
    rest = sorted(s for s in lafan if not s.endswith("subject5"))
    rng.shuffle(rest)
    windows = lambda takes: [f"{s}_f{300 * k:06d}" for s in takes for k in range(60)]
    return dict(sets, test_lafan=windows(s for s in sorted(lafan) if s.endswith("subject5")), valid_lafan=windows(rest[:9]), practice_lafan=windows(rest[9:]))


def split(a):
    names = [Path(r[5]).stem for r in clips.catalogue() if r[4] == "1"]
    a.out.mkdir(parents=True, exist_ok=True)
    for kind, candidates in draw(names, [f.stem for f in a.lafan.glob("*.csv")], a.seed).items():
        done = pool_map([(n, str(a.lafan), None) for n in candidates], a.workers)
        good = sorted((n for n, why in done if why == "ok"), key=lambda n: hashlib.sha256(n.encode()).hexdigest())  # a fixed random order
        (a.out / f"{kind}.txt").write_text("".join(f"{n}\n" for n in good[:QUOTA[kind]]))
        print(f"{kind:18s} {len(done)} candidates, {len(good)} fit, {min(len(good), QUOTA[kind])} taken;", dict(collections.Counter(w for _, w in done)), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest="what", required=True)
    bones, build, new = s.add_parser("bones"), s.add_parser("clips"), s.add_parser("split")
    bones.add_argument("--archive", type=Path, required=True)
    bones.add_argument("--tools", type=Path, required=True)
    build.add_argument("--sets", default="practice,valid", help="comma list of practice, valid, test")
    new.add_argument("--out", type=Path, required=True)
    new.add_argument("--seed", type=int, default=20261231)
    for q in (build, new):
        q.add_argument("--lafan", type=Path, default=HOME / "data/lafan1/g1")
    for q in (bones, build, new):
        q.add_argument("--workers", type=int, default=os.cpu_count())
    a = p.parse_args()
    dict(bones=build_store, clips=build_clips, split=split)[a.what](a)


if __name__ == "__main__":
    main()
