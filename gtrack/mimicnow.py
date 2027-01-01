"""MimicNow (arXiv 2612.39768, github wangyenjen/MimicNow 438fdcc, Apache-2.0) in this referee, for comparison: the released policy of seed 0.

Inputs as in its mdp.obs and motion.goal: joint encoders, pelvis gyro and gravity, previous action, the reference's pelvis orientation against the
robot's, and ten future reference frames relative to the reference itself. It reads NO world position. Trained on all 129,514 BONES-SEED clips, so BONES-SEED motions are training data for it; LAFAN1 is not.

    python -m gtrack.mimicnow CHECKPOINT.pt OUT.npz     converts the weights (needs torch) and checks this file against the authors' network code
"""
import sys
from collections import deque
from pathlib import Path

import numpy as np

from cbwbt import plant
from cbwbt.motion import rotate_inverse

from . import contract as C
from .trackers import OwnGains

SIGN = np.array([-1. if "_roll_" in n or "_yaw_" in n else 1. for n in plant.JOINTS])
PERM = np.array([plant.JOINTS.index(n.replace("left_", "@").replace("right_", "left_").replace("@", "right_")) for n in plant.JOINTS])
VEC, AXIAL, ROT6 = [1., -1, 1], [-1., 1, -1], [1., -1, -1, 1, 1, -1]
OBS_PERM = np.r_[PERM, 29 + PERM, 58:64, 64 + PERM, 93:99]
OBS_SIGN = np.r_[SIGN, SIGN, AXIAL, VEC, SIGN, ROT6].astype(np.float32)
GOAL_PERM = np.concatenate([73 * k + np.r_[0:15, 15 + PERM, 44 + PERM] for k in range(10)])
GOAL_SIGN = np.tile(np.r_[VEC, ROT6, VEC, AXIAL, SIGN, SIGN], 10).astype(np.float32)


def elu(x):
    return np.where(x > 0, x, np.expm1(np.minimum(x, 0)))


class MimicNow(OwnGains):
    """The gains differ from the referee's at the wrists' pitch and yaw only (16.8 against 4.8 Nm/rad)."""

    def __init__(self, path):
        path = Path(path)
        w = self.w = dict(np.load(path / "mimicnow_seed0.npz" if path.is_dir() else path))
        self.default, self.alpha, self.ratio = (w[f"prior.{k}"] for k in ("default_q", "alpha", "kd_over_kp"))
        self.kp = .25 * plant.EFFORT / self.alpha  # its action scale is a quarter of the torque limit over the stiffness
        self.kd = self.kp * self.ratio

    def net(self, name, x):
        for i in (0, 2, 4, 6, 8):
            x = x @ self.w[f"{name}.{i}.weight"].T + self.w[f"{name}.{i}.bias"]
            x = elu(x) if i < 8 else x
        return x

    def policy(self, hist, goal):
        """hist [10, 99] oldest first, goal [730] -> action: the mean of the network and its mirror image."""
        w, o = self.w, np.stack((hist, hist[:, OBS_PERM] * OBS_SIGN)).astype(np.float32)
        g = np.stack((goal, goal[GOAL_PERM] * GOAL_SIGN)).astype(np.float32)
        z = np.tanh(self.net("enc", (g - w["goal_norm.mean"]) / np.sqrt(w["goal_norm.var"] + 1e-4)))
        r = self.net("dec", np.concatenate((z, ((o - w["obs_norm.mean"]) / np.sqrt(w["obs_norm.var"] + 1e-4)).reshape(2, -1)), 1))
        a = r + (g[:, 15:44] - self.default + .25 * self.ratio * 10 * g[:, 44:73]) / self.alpha
        return .5 * (a[0] + a[1][PERM] * SIGN)

    def reset(self, obs, preview):
        self.past, self.last = None, np.zeros(29)

    def goal(self, preview):
        at = np.minimum(np.arange(1, 11), len(preview) - 1)
        q, v = preview.qpos[at], preview.qvel[at]
        half = C.yaw(preview.qpos[0, 3:7]) / 2
        back = np.broadcast_to([np.cos(half), 0, 0, -np.sin(half)], (10, 4))
        R = C.matrix(C.mul(back, q[:, 3:7]))
        return np.concatenate((C.rotate(back, q[:, :3] - preview.qpos[0, :3]), R[:, :, :2].reshape(10, 6), rotate_inverse(q[:, 3:7], v[:, :3]), v[:, 3:6], q[:, 7:], .1 * v[:, 6:]), 1).ravel()

    def act(self, obs, preview):
        quat = obs.quat[-1]
        # The heading of an IMU alone drifts; like its authors' simulator, which gives the true orientation, it gets the heading of the odometry.
        half = .5 * float(C.wrap(C.measured_base(obs.anchor, preview.qpos[0, :3], preview.qpos[0, 3:7])[3] - C.yaw(quat)))
        quat = C.mul(np.array([np.cos(half), 0, 0, np.sin(half)]), quat)
        rel = C.matrix(C.mul(C.conj(quat), preview.qpos[0, 3:7]))
        o = np.concatenate((obs.joint_pos[-1] - self.default, obs.joint_vel[-1], obs.gyro[-1], C.rotate(C.conj(quat), np.array([0., 0, -1])), self.last, rel[:, :2].ravel()))
        if self.past is None:
            self.past = deque([o] * 10, maxlen=10)
        else:
            self.past.append(o)
        self.last = self.policy(np.array(self.past), self.goal(preview))
        return self.default + self.alpha * self.last


def convert(source, target):
    import types, torch
    ck = torch.load(source, map_location="cpu", weights_only=True)
    np.savez(target, **{k: v.numpy() for k, v in ck["pi"].items()})
    # The authors' classes, without Isaac Lab: only names are needed from it.
    class Any:
        def __init__(self, *a, **k): self.__dict__.update(k)
        InitialStateCfg = None
    Any.InitialStateCfg = Any
    for n in ("isaaclab", "isaaclab.sim", "isaaclab.actuators", "isaaclab.assets"):
        sys.modules[n] = types.ModuleType(n)
    sys.modules["isaaclab"].sim = sys.modules["isaaclab.sim"]
    for n in ("UsdFileCfg", "RigidBodyPropertiesCfg", "ArticulationRootPropertiesCfg"): setattr(sys.modules["isaaclab.sim"], n, Any)
    sys.modules["isaaclab.actuators"].ImplicitActuatorCfg = Any; sys.modules["isaaclab.assets"].ArticulationCfg = Any
    sys.path.insert(0, str(Path(source).resolve().parents[1]))
    from mimicnow.networks import Policy
    a = ck["architecture"]
    pi = Policy(99, 730, hist=10, hidden=tuple(a["policy_hidden"]), encoder_hidden=a["encoder_hidden"], action_prior=a["action_prior"], action_prior_rho=a["action_prior_rho"])
    pi.load_state_dict(ck["pi"]); pi.eval()
    from mimicnow.robot import G1_JOINT_NAMES
    assert G1_JOINT_NAMES == plant.JOINTS
    mine, rng, worst = MimicNow(target), np.random.default_rng(0), 0.
    for _ in range(50):
        h, g = (rng.normal(size=s).astype(np.float32) for s in ((10, 99), (730,)))
        with torch.no_grad():
            b = pi(torch.tensor(h)[None], torch.tensor(g)[None])[0].numpy()
        worst = max(worst, float(np.abs(mine.policy(h, g) - b).max() / np.abs(b).max()))
    print("largest relative difference to the authors' network", worst)


if __name__ == "__main__":
    convert(*sys.argv[1:3])
