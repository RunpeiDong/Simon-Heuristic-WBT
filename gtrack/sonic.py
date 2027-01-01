"""SONIC v1.0 (NVIDIA GEAR-SONIC, public ONNX pair) in this referee, for comparison.

It has no input for the position of the base: it reads the encoders, the IMU (newest row of `obs`) and the preview, nothing else. At the first step it turns
the reference by the difference of the two headings, as NVIDIA's deployment does; from then on it follows the heading of the IMU, which drifts here.
Files: Hugging Face nvidia/GEAR-SONIC @ 6733128, top level (v1.0; sonic_v1_1/ there is v1.1).
"""
import hashlib
from collections import deque
from pathlib import Path

import numpy as np

from cbwbt import plant

from . import contract as C
from .trackers import OwnGains

SHA256 = dict(model_encoder="013ab0287236aa2721e13f1e936d699db982302d0de0bfcdae76d5c3245362d3",
              model_decoder="c7241a123eaa36b5d64bad19540efde93cac1ad443bd4572fd12ca99898118ed")
SPAN = np.arange(10) * 5
# part of the joint's name: kp, kd, torque limit in training (sets the action's scale), default angle. The first match counts.
TABLE = [("hip_pitch", 99.098427782326, 6.3088018536769574, 139, -.312), ("hip_roll", 99.098427782326, 6.3088018536769574, 139, 0),
         ("hip_yaw", 40.17923847366998, 2.5578897651010553, 88, 0), ("knee", 99.098427782326, 6.3088018536769574, 139, .669),
         ("ankle_pitch", 28.501246197377824, 1.8144456866367065, 50, -.363), ("ankle_roll", 28.501246197377824, 1.8144456866367065, 50, 0),
         ("waist_yaw", 40.17923847366998, 2.5578897651010553, 88, 0), ("waist", 28.501246197377824, 1.8144456866367065, 50, 0),
         ("shoulder_pitch", 14.250623098688912, .9072228433183532, 25, .2), ("left_shoulder_roll", 14.250623098688912, .9072228433183532, 25, .2),
         ("right_shoulder_roll", 14.250623098688912, .9072228433183532, 25, -.2), ("shoulder_yaw", 14.250623098688912, .9072228433183532, 25, 0),
         ("elbow", 14.250623098688912, .9072228433183532, 25, .6), ("wrist_roll", 14.250623098688912, .9072228433183532, 25, 0),
         ("wrist", 16.77832748185191, 1.0681415022205298, 5, 0)]
# The networks count the joints breadth first (Isaac Lab): WIRE[i] is the place of their joint i in our order.
WIRE = np.array([0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10, 16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28])
INPUTS, POSITIONS, RATES, TURNS = 1762, slice(4, 294), slice(294, 584), slice(601, 661)  # entry 0 is the mode: 0 for a robot reference


class Sonic(OwnGains):
    def __init__(self, folder):
        import onnxruntime as ort
        o = ort.SessionOptions(); o.intra_op_num_threads = o.inter_op_num_threads = 1
        files = [Path(folder) / f"{n}.onnx" for n in SHA256]
        for f in files:
            assert hashlib.sha256(f.read_bytes()).hexdigest() == SHA256[f.stem], f"{f} is not the released SONIC v1.0"
        self.enc, self.dec = (ort.InferenceSession(str(f), o, providers=["CPUExecutionProvider"]) for f in files)
        rows = np.array([next(r for r in TABLE if r[0] in n)[1:] for n in plant.JOINTS])
        self.kp, self.kd, limit, self.default = rows.T
        self.scale = .25 * limit / self.kp

    def reset(self, obs, preview):
        self.past, self.last, self.turn = None, np.zeros(29, np.float32), None

    def act(self, obs, preview):
        q = obs.quat[-1]
        about = lambda a: np.array([np.cos(a / 2), 0, 0, np.sin(a / 2)])
        if self.turn is None:
            self.turn = about(float(C.yaw(q) - C.yaw(preview.qpos[0, 3:7])))
        at = np.minimum(SPAN, len(preview) - 1)
        x = np.zeros(INPUTS, np.float32)
        x[POSITIONS], x[RATES] = preview.qpos[at, 7:][:, WIRE].ravel(), preview.qvel[at, 6:][:, WIRE].ravel()
        goal = C.mul(np.broadcast_to(self.turn, (10, 4)), preview.qpos[at, 3:7])
        x[TURNS] = C.matrix(C.mul(np.broadcast_to(C.conj(q), (10, 4)), goal))[:, :, :2].ravel()
        token = self.enc.run(None, {self.enc.get_inputs()[0].name: x[None]})[0].ravel()
        now = (obs.gyro[-1], (obs.joint_pos[-1] - self.default)[WIRE], obs.joint_vel[-1][WIRE], self.last, C.rotate(C.conj(q), np.array([0., 0, -1])))
        if self.past is None:
            self.past = [deque([np.array(v, float)] * 10, maxlen=10) for v in now]  # a full history of the first reading
        else:
            for buffer, v in zip(self.past, now):
                buffer.append(np.array(v, float))
        y = np.concatenate([token, *(np.concatenate(b) for b in self.past)]).astype(np.float32)
        self.last = np.clip(self.dec.run(None, {self.dec.get_inputs()[0].name: y[None]})[0].ravel(), -100, 100).astype(np.float32)
        target = self.default.copy()
        target[WIRE] += self.last.astype(float) * self.scale[WIRE]
        return target
