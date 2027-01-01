"""The errors of one run over time, to see how it fails.

    python -m gtrack.trace CONTROLLER MOTION [--seed 0] [--condition train]

MOTION: what gtrack/clips.py can load, or the name of a clip in data/clips.
"""
import argparse
from pathlib import Path

import mujoco
import numpy as np

from cbwbt import plant

from . import clips, contract as C, episode
from .trackers import make


def find(name):
    """Path of a motion given by path, by the name of a clip in data/clips, or as bones_N."""
    if Path(name).exists() or name.startswith("bones_"):
        return name
    if name == "example":
        return str(clips.HOME / "examples/example_g1.npz")
    found = sorted((clips.HOME / "data/clips").glob(f"*/{name.removesuffix('.npz')}.npz"))
    if not found:
        raise SystemExit(f"no motion {name}: not a file, not bones_N, not in data/clips")
    return str(found[0])


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("controller")
    p.add_argument("motion")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--condition", default="train")
    a = p.parse_args()
    who = a.controller if ":" in a.controller else f"program:{a.controller}"
    path, model = find(a.motion), plant.build()
    ref, (controller, tracker) = clips.load(path, model), make(who)
    r, log = episode.run(controller, model, ref, path, a.seed, a.condition, trace=True, tracker=tracker)
    print({k: round(v, 2) if isinstance(v, float) else v for k, v in r.items()})
    print("    t | robot - reference: x, y, z cm, heading deg | speed x, y m/s: reference -> robot | ankle height L R m: reference, robot | tilt deg")
    data, feet = mujoco.MjData(model), [model.body(plant.TRACKED[i]).id for i in (3, 6)]
    for k in range(0, len(log), 10):
        q, goal = log[k][0], ref.qpos[k + 1]
        data.qpos[:] = q
        mujoco.mj_kinematics(model, data)
        x, y, z = 100 * (q[:3] - goal[:3])
        turn = np.degrees(C.wrap(C.yaw(q[3:7]) - C.yaw(goal[3:7])))
        speed = (q[:2] - log[max(k - 1, 0)][0][:2]) / .02
        want, tilt = ref.qvel[k + 1], np.degrees(np.arccos(np.clip(C.matrix(q[3:7])[2, 2], -1, 1)))
        print(f"{k * .02:5.1f} | {x:6.1f} {y:6.1f} {z:6.1f} {turn:6.1f} | {want[0]:5.2f} {want[1]:5.2f} -> {speed[0]:5.2f} {speed[1]:5.2f} |"
              f" {ref.pos[k + 1, 3, 2]:.2f} {ref.pos[k + 1, 6, 2]:.2f}, {data.xpos[feet[0], 2]:.2f} {data.xpos[feet[1], 2]:.2f} | {tilt:5.1f}")


if __name__ == "__main__":
    main()
