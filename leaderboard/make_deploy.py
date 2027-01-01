"""Write OUT/NAME/{policy.yaml, policy.onnx} for a program folder (KIND program) or MimicNow (KIND mimicnow).

    python make_deploy.py NAME KIND CONTROLLER PROJECT ROBOT OUT"""
import json
import sys
from pathlib import Path

import onnx
import yaml
from onnx import TensorProto, helper

from sim2real.config.robots.g1 import G1_CFG

name, kind, controller, project, robot, out = sys.argv[1:7]
joints, bodies = list(G1_CFG.joint_names), list(G1_CFG.body_names)
if kind == "mimicnow":  # mimicnow/robot.py: kp = armature (20 pi)^2, kd = 4 armature 20 pi, scale = torque limit / (4 kp), with its training's torque limits
    import numpy as np
    w = np.load(next(Path(controller).glob("*.npz")))
    effort = [139 if "hip_roll" in n or "knee" in n else 88 if "hip" in n or "waist_yaw" in n else 50 if "ankle" in n or "waist" in n
              else 5 if "wrist_pitch" in n or "wrist_yaw" in n else 25 for n in joints]
    kp = .25 * np.array(effort) / w["prior.alpha"]
    kd = kp * w["prior.kd_over_kp"]
    arm = [.025101925 if e == 139 else .01017752 if e == 88 else .00721945 if e == 50 else .00425 if e == 5 else .003609725 for e in effort]
    assert np.allclose(kp, np.array(arm) * (20 * np.pi) ** 2, rtol=1e-4) and np.allclose(kd, 80 * np.pi * np.array(arm), rtol=1e-4)
else:
    t = json.loads((Path(robot) / "robot.json").read_text())["joints"]
    assert [j["name"] for j in t] == joints
    kp, kd = [j["kp"] for j in t], [j["kd"] for j in t]
folder = Path(out) / name
folder.mkdir(parents=True, exist_ok=True)
(folder / "policy.yaml").write_text(yaml.safe_dump(dict(
    observation=dict(targets=dict(targets=dict(_target_="heuristic_hero_s.targets", project=project, robot=robot, controller=controller, kind=kind,
                                           first=-1))),
    joint_names_simulation=joints, body_names_simulation=bodies, policy_joint_names=joints, action_scale=1.0, default_joint_pos={".*": 0.0},
    joint_kp=dict(zip(joints, map(float, kp))), joint_kd=dict(zip(joints, map(float, kd))),
    motion=dict(motion_backend="npz", future_steps=[0], joint_names=joints, body_names=bodies, root_body_name="pelvis", anchor_body_name="pelvis")), sort_keys=False))
v = [helper.make_tensor_value_info(n, TensorProto.FLOAT, [29]) for n in ("targets", "action")]
g = helper.make_graph([helper.make_node("Identity", ["targets"], ["action"])], "identity", v[:1], v[1:])
onnx.save(helper.make_model(g, opset_imports=[helper.make_opsetid("", 17)], ir_version=9), folder / "policy.onnx")
