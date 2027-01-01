"""The tracker in plain MuJoCo: everything that it has to be given, and nothing else.   python examples/minimal_loop.py [MOTION]

World frame: z up, metres. Quaternions are w, x, y, z and turn vectors of the body into the world. Joints: the 29 of robots/unitree_g1/robot.json, in that
order, rad. No noise, no delay and an exact base here; gtrack/episode.py has them. docs/tracker.md explains every input.
"""
import sys
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from cbwbt import plant
from gtrack import clips, contract as C
from gtrack.trackers import make

LINKS = [plant.TRACKED[0], plant.TRACKED[10], plant.TRACKED[13]]  # pelvis, left and right wrist-yaw link
SLOTS = [0, 10, 13]                                               # the same among the 14 bodies of a reference
TICK, PER_STEP = .005, 4                                          # s of one sensor row and physics step; rows and steps per command (50 Hz)


class Sensors:
    """One row per 5 ms. The IMU sits in the pelvis and has the pelvis's axes."""

    def __init__(self, model):
        self.place, self.before, self.rows = model.site(plant.IMUS[0]).pos.copy(), None, []  # m, of the IMU in the pelvis frame

    def read(self, data):
        q, v = data.qpos, data.qvel
        R = C.matrix(q[3:7])
        velocity = v[:3] + R @ np.cross(v[3:6], self.place)                    # m/s, world, of the IMU
        rise = (velocity - self.before) / TICK if self.before is not None else np.zeros(3)
        self.before = velocity
        self.rows.append(dict(gyro=v[3:6].copy(),                              # rad/s, pelvis frame
                              accel=R.T @ (rise + [0, 0, 9.81]),               # m/s^2, pelvis frame, +9.81 along z when upright at rest
                              quat=q[3:7].copy(),                              # orientation of the pelvis; its heading may drift on a robot
                              joint_pos=q[7:].copy(), joint_vel=v[6:].copy()))  # rad, rad/s, encoders

    def packet(self):
        """All rows since the last call, oldest first: 1 at the first call, 4 at every later one."""
        rows, self.rows = self.rows, []
        return {k: np.array([r[k] for r in rows]) for k in rows[0]}


def main(motion="example"):
    from gtrack.trace import find
    model = plant.build()                                    # MuJoCo model of the G1 with position drives: torque = kp (target - q) - kd dq
    data, arm = mujoco.MjData(model), mujoco.MjData(model)
    ref = clips.load(find(motion), model)                    # 50 Hz: qpos [T, 36] = pelvis xyz, quaternion, joints; velocities and body poses
    controller, _ = make(f"program:{clips.HOME / 'controller'}")
    data.qpos[:], data.qvel[:] = ref.qpos[0], ref.qvel[0]    # the robot starts at the first frame of the reference
    sensors, ids, last = Sensors(model), [model.body(n).id for n in LINKS], len(ref) - 1
    sensors.read(data)
    issued, history, errors = [], np.zeros((C.EE_HISTORY, 18)), []
    controller.reset(None, ref.window(0, 51))
    for k in range(last):
        measured_p, measured_q = data.qpos[:3].copy(), data.qpos[3:7].copy()  # pelvis in the world: on a robot from odometry or motion capture
        ahead = np.minimum(k + C.ANCHOR_STEPS, last)                          # frames now, 0.1 .. 0.4 s ahead
        anchor = C.anchor(measured_p, measured_q, ref.qpos[ahead, :3], ref.qpos[ahead, 3:7])  # [55] global delta of the base
        arm.qpos[:] = np.r_[0, 0, 0, 1, 0, 0, 0, data.qpos[7:]]               # forward kinematics of the encoders, pelvis at the origin
        mujoco.mj_kinematics(model, arm)
        ee = C.ee_delta(arm.xpos[ids], arm.xquat[ids], ref.pos[k, SLOTS], ref.quat[k, SLOTS])  # [18] palms minus those of the reference, pelvis frames
        history = np.vstack((history[1:], ee))                                # [5, 18] oldest first (v1.0 reads neither ee nor ee_hist)
        obs = SimpleNamespace(step=k, issued=np.array(issued).reshape(-1, model.nu),  # [k, 29] all targets sent so far
                              anchor=anchor, ee=ee, ee_hist=history, **sensors.packet())
        target = controller.act(obs, ref.window(k, min(k + 51, last + 1)))    # [29] rad; the preview is the reference from now to 1 s ahead
        issued.append(target)
        data.ctrl[:] = target                                                 # held for 20 ms
        for _ in range(PER_STEP):
            mujoco.mj_step(model, data)
            sensors.read(data)
        mujoco.mj_forward(model, data)
        palm = lambda p, q: p[1:] + C.rotate(q[1:], C.PALM)
        off = palm(data.xpos[ids], data.xquat[ids]) - palm(ref.pos[k + 1, SLOTS], ref.quat[k + 1, SLOTS])
        errors.append([np.linalg.norm(data.qpos[:2] - ref.qpos[k + 1, :2]), abs(data.qpos[2] - ref.qpos[k + 1, 2]), np.linalg.norm(off, axis=1).mean()])
    base, height, palms = 100 * np.mean(errors, 0)
    print(f"{last * .02:.1f} s. Mean errors in the world: base {base:.1f} cm on the ground and {height:.1f} cm in height, palms {palms:.1f} cm")
    return base, height, palms


if __name__ == "__main__":
    main(*sys.argv[1:2])
