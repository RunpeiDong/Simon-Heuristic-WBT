"""heuristic-humanoid (https://github.com/cr8br0ze/heuristic-humanoid, folder G1-Boneseed-tracker) in this referee, for comparison.

A feedback controller in C with fixed parameters. It has no input for the position of the base: it reads the encoders, the IMU (newest row of `obs`), its own
last command and ten goals of the preview, 1 to 46 frames ahead; of the reference's position only displacements within the preview. Inputs as in its own
demo.py, gains from the table there, neutral pose and action scale from its C code.
"""
import importlib
import sys
from pathlib import Path

import numpy as np

from cbwbt import plant

from . import contract as C
from .trackers import OwnGains


def load(folder):
    """Its modules `controller` and `demo`, without leaving those common names in sys.modules."""
    names, folder = ("controller", "demo"), str(Path(folder).resolve())
    saved = {n: sys.modules.pop(n) for n in names if n in sys.modules}
    sys.path.insert(0, folder)
    try:
        return [importlib.import_module(n) for n in names]
    finally:
        sys.path.remove(folder)
        for n in names:
            sys.modules.pop(n, None)
        sys.modules.update(saved)


class HeuristicHumanoid(OwnGains):
    def __init__(self, folder):
        self.code, demo = load(folder)
        assert [n + "_joint" for n in self.code.JOINTS] == plant.JOINTS
        self.policy = self.code.Controller()
        self.kp, self.kd = (np.array([m[i] for m in demo.MOTORS]) for i in (3, 4))
        self.default = self.policy.neutral

    def reset(self, obs, preview):
        self.policy.reset()

    def act(self, obs, preview):
        R = C.matrix(obs.quat[-1])
        at = np.minimum(self.code.PREVIEW, len(preview) - 1)
        turn = C.matrix(preview.qpos[at, 3:7])
        shift = (preview.qpos[at, :3] - preview.qpos[at[0], :3]) @ turn[0]
        goals = self.code.command_window(preview.qpos[at, 7:], preview.qvel[at, 6:], shift, R.T @ turn)
        return self.policy.act(obs.joint_pos[-1], obs.joint_vel[-1], obs.gyro[-1], -R[2], goals)
