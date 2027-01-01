"""Our program and MimicNow as an observation term of the integrated sim2sim evaluator.

The term runs the controller and returns its 29 joint targets; the deploy YAML names an identity ONNX as the policy, with default pose 0 and scale 1,
so that the targets pass through unchanged. No file of the evaluator is changed besides the import of this module.

Per call (50 Hz) the controller gets what gtrack/episode.py gives it, without noise:
    gyro, accel, quat, joint_pos, joint_vel   one row per 5 ms since the last call. The rows between two calls are read at the start of every
                                              physics step through MuJoCo's own control callback (it writes nothing); the last row is the present state.
    issued, step                              its own past targets
    anchor [55], ee [18], ee_hist [5, 18]     gtrack/contract.py; anchor reads the root position and heading of the simulator (state_processor.root_pos_w)
    preview                                   evaluator frames motion_t + first .. 50 later (1 s), velocities and body poses from our model of this robot

`first` = -1: the controller's present frame is the evaluator's motion step minus one. The evaluator advances its step before it calls the policy, so this is the
frame of the same instant as the measured state (README.md). MimicNow's goal is then the ten frames after the present one, as in its training.
"""
from __future__ import annotations

import atexit
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import mujoco
import numpy as np

from sim2real.rl_policy.observations.base import Observation

H = 0.005
UP = np.array([0.0, 0.0, 9.81])


class targets(Observation, namespace="heuristic_hero_s"):
    """`project`: folder with cbwbt/ and gtrack/. `robot`: folder with model.xml and robot.json. `controller`: program folder, or that of MimicNow."""

    def __init__(self, project: str, robot: str, controller: str, kind: str = "program", first: int = -1, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        os.environ["CBWBT_ROBOT"] = str(Path(robot).resolve())
        sys.path.insert(0, str(Path(project).resolve()))
        from cbwbt import evaluate, plant
        from gtrack import clips, contract

        self.C, self.clips, self.model = contract, clips, plant.build()
        assert list(self.state_processor.joint_names) == plant.JOINTS
        self.first = int(first)
        if kind == "mimicnow":
            from gtrack.mimicnow import MimicNow
            self.controller = MimicNow(controller)
        else:
            self.controller = evaluate.load_controller(controller)(plant.build())
        self.arm = self.model.site(plant.IMUS[0]).pos.copy()
        self.fk = mujoco.MjData(self.model)
        self.links = [self.model.body(plant.TRACKED[i]).id for i in (0, *contract.WRISTS)]
        self.sim, self.cpu = None, []
        atexit.register(self.report)

        s = self.state_processor
        n, pelvis = int(s.motion_length), s.motion_body_names.index("pelvis")
        m = s.motion_dataset.get_slice(np.array([0]), np.array([0]), np.arange(n))
        joints = [s.motion_joint_names.index(x) for x in plant.JOINTS]
        self.qpos = np.concatenate((m.body_pos_w[0, :, pelvis], m.body_quat_w[0, :, pelvis], m.joint_pos[0][:, joints]), 1).astype(float)
        self.ref = clips.build_reference(self.qpos, self.model)
        self.qpos = self.ref.qpos

    def report(self) -> None:
        if self.cpu:  # the planner stops early at 15.5 ms of processor time; then a result depends on the computer
            c = np.array(self.cpu)
            print(f"CONTROLLER_CPU steps {len(c)} median {np.median(c):.2f} p99 {np.percentile(c, 99):.2f} max {c.max():.2f} over15ms {(c > 15).sum()} "
                  f"faults {getattr(getattr(self.controller, 'planner', None), 'faults', 0)}", flush=True)

    def window(self, k: int):
        """Frames k .. k + 50. The velocities of the last one are backward differences, so that nothing after it is used."""
        w = self.ref.window(k, min(k + 51, len(self.ref)))
        if k + 51 < len(self.ref):
            last = self.clips.build_reference(self.qpos[k + 49 : k + 51], self.model, self.fk)
            w = type(w)(*(getattr(w, f).copy() for f in w.__dataclass_fields__))
            for f in ("qvel", "lin", "ang"):
                getattr(w, f)[-1] = getattr(last, f)[-1]
        return w

    def _control_callback(self, model, data) -> None:
        """Called by every mj_step of the evaluator, before it moves the state."""
        self.sim = data
        if self.seen:
            self.seen = False  # this state was the last row of the packet before
        else:
            self.sample(data)

    def sample(self, data) -> None:
        q, v = data.qpos.copy(), data.qvel.copy()
        R = self.C.matrix(q[3:7])
        velocity, accel = v[:3] + R @ np.cross(v[3:6], self.arm), np.full(3, np.nan)
        if self.before is not None:
            accel = self.before[0].T @ ((velocity - self.before[1]) / H + UP)
        self.before = R, velocity
        self.rows.append((v[3:6], accel, q[3:7], q[7:], v[6:]))

    def reset(self) -> None:
        # The evaluator has just placed the robot; its mj_forward went through this callback if it was installed already.
        self.rows, self.before, self.seen, self.issued = [], None, False, []
        self.hist = np.zeros((self.C.EE_HISTORY, 18))
        mujoco.set_mjcb_control(None)
        self.controller.reset(None, self.window(0))

    def compute(self) -> np.ndarray:
        mujoco.set_mjcb_control(None)  # the program simulates with the same library
        try:
            return self._compute()
        finally:
            mujoco.set_mjcb_control(self._control_callback)

    def _compute(self) -> np.ndarray:
        C, s, ref = self.C, self.state_processor, self.ref
        k, step = max(int(s.motion_t[0]) + self.first, 0), len(self.issued)
        if step:
            self.sample(self.sim)
        else:  # no physics step yet: the evaluator's 50 Hz state, at rest
            self.sample(SimpleNamespace(qpos=np.concatenate((s.root_pos_w, s.root_quat_w, s.joint_pos)).astype(float),
                                        qvel=np.concatenate((s.root_lin_vel_w, s.root_ang_vel_b, s.joint_vel)).astype(float)))
        self.seen = True
        rows, self.rows = self.rows, []
        obs = SimpleNamespace(step=step, issued=np.array(self.issued).reshape(-1, 29),
                              **{n: np.array(x) for n, x in zip(("gyro", "accel", "quat", "joint_pos", "joint_vel"), zip(*rows))})
        assert len(rows) == (4 if step else 1) and np.abs(obs.joint_pos[-1] - s.joint_pos).max() < 1e-5
        at = np.minimum(k + C.ANCHOR_STEPS, len(ref) - 1)
        q = np.asarray(s.root_quat_w, float)
        obs.anchor = C.anchor(np.asarray(s.root_pos_w, float), q / np.linalg.norm(q), ref.qpos[at, :3], ref.qpos[at, 3:7])
        self.fk.qpos[:3], self.fk.qpos[3:7], self.fk.qpos[7:] = 0, (1, 0, 0, 0), obs.joint_pos[-1]
        mujoco.mj_kinematics(self.model, self.fk)
        slots = [0, *C.WRISTS]
        obs.ee = C.ee_delta(self.fk.xpos[self.links], self.fk.xquat[self.links], ref.pos[k][slots], ref.quat[k][slots])
        self.hist = np.vstack((self.hist[1:], obs.ee))
        obs.ee_hist = self.hist.copy()
        view, begin = self.window(k), time.thread_time()
        target = np.asarray(self.controller.act(obs, view), float).ravel()
        self.cpu.append(1e3 * (time.thread_time() - begin))
        if target.shape != (29,) or not np.isfinite(target).all():
            raise FloatingPointError("invalid target")
        self.issued.append(target)
        return target.astype(np.float32)
