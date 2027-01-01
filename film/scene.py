"""Runs for a film: trackers on the same motion with the same hidden draws, written as link poses for film/render.py.

    python film/scene.py OUT.npz MOTION CONTROLLER [CONTROLLER ...] [--seed 0] [--condition train] [--ghost] [--apart 1.2]

CONTROLLER: a controller folder, or KIND:FOLDER (gtrack/trackers.py). --ghost adds the reference as a translucent robot to each of them,
--apart moves the trackers this many metres away from each other.
"""
import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cbwbt import plant
from gtrack import clips, episode
from gtrack.trace import find
from gtrack.trackers import make


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("out", type=Path)
    p.add_argument("motion")
    p.add_argument("controllers", nargs="+")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--condition", default="train")
    p.add_argument("--ghost", action="store_true")
    p.add_argument("--apart", type=float, default=0.)
    p.add_argument("--fps", type=int, default=25, choices=(10, 25, 50))
    a = p.parse_args()
    path, model = find(a.motion), plant.build()
    ref, paths = clips.load(path, model), []
    for w in a.controllers:
        controller, tracker = make(w if ":" in w else f"program:{w}")
        r, log = episode.run(controller, model, ref, path, a.seed, a.condition, trace=True, tracker=tracker)
        print(w, r["fail"] or "finished", f"{r['steps'] * plant.DT:.1f} s, base {r['root_xy_cm']:.1f} cm, palms {r['ee_global_cm']:.1f} cm")
        paths.append(np.array([x[0] for x in log]))
    robots = [(q, i, False) for i, q in enumerate(paths)] + ([(ref.qpos[1:], i, True) for i in range(len(paths))] if a.ghost else [])
    frames = range(0, max(map(len, paths)), 50 // a.fps)
    pos, quat = np.empty((len(frames), len(robots), model.nbody, 3), np.float32), np.empty((len(frames), len(robots), model.nbody, 4), np.float32)
    data = mujoco.MjData(model)
    for t, k in enumerate(frames):
        for i, (q, place, _) in enumerate(robots):
            data.qpos[:] = q[min(k, len(q) - 1)]  # a robot that fell stays where it is
            data.qpos[1] += place * a.apart
            mujoco.mj_kinematics(model, data)
            pos[t, i], quat[t, i] = data.xpos, data.xquat
    np.savez_compressed(a.out, bodies=[model.body(i).name for i in range(model.nbody)], pos=pos, quat=quat, ghost=[g for *_, g in robots], fps=a.fps)


if __name__ == "__main__":
    main()
