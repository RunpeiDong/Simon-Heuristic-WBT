"""World-frame errors from the trajectories that the evaluator saved. Same failure frame as its Progress and the same fixed initial XY/yaw alignment as its
Global Root (sim2real.utils.root_metrics); its own functions are imported, nothing of it is changed.

    PYTHONPATH=scripts/tracking_experiment python world_metrics.py OUT_DIR      from the root of the evaluator's clone
        writes OUT_DIR/world_metrics.json (means per split) and OUT_DIR/<split>/world_metrics.csv (per motion)

Per motion, over the frames before the failure (all but the evaluator's terminal sentinel if there is none), then the mean over motions:
    base_m, base_end_m     pelvis, XYZ distance: mean, and at the last of those frames
    bodies_m               the tracked bodies of Body Pos, mean distance
    wrists_m, palms_m      wrist-yaw link origins; palm points = wrist-yaw frame + (.0415, +-.003, 0) m
    heading_rad            pelvis heading
    wrist_ori_rad          wrist-yaw links, angle between world orientations
The evaluator saves body poses one physics step (5 ms) older than the root pose, because mj_step leaves xpos at the start of the step. base_* and
heading come from the root pose, the rest from the bodies, as in its own metrics.
The official Global Root is taken at the last recorded frame even after a failure; base_end_m stops at the failure frame.
"""
import csv
import json
import sys
from pathlib import Path

import numpy as np

import compute_tracking_metrics as T
from sim2real.utils.math import quat_conjugate, quat_mul, quat_rotate_numpy
from sim2real.utils.root_metrics import align_root_positions, root_endpoint_index

PALM = np.array([[.0415, .003, 0.], [.0415, -.003, 0.]])


def yaw(q):
    return np.arctan2(2 * (q[..., 0] * q[..., 3] + q[..., 1] * q[..., 2]), 1 - 2 * (q[..., 2] ** 2 + q[..., 3] ** 2))


def one(path, row):
    d = dict(np.load(path, allow_pickle=False))
    names = [str(n) for n in d["body_names"]]
    last = root_endpoint_index(d["motion_t"], int(d["motion_length"]))
    end = int(row["termination_idx"]) if int(row["terminated"]) else last + 1
    end = max(1, min(end, last + 1))
    rp, rq, mp, mq = (d[k].astype(float) for k in ("robot_body_pos_w", "robot_body_quat_w", "motion_body_pos_w", "motion_body_quat_w"))
    Rp, Rq, Mp, Mq = (d[k].astype(float) for k in ("robot_root_pos_w", "robot_root_quat_w", "motion_root_pos_w", "motion_root_quat_w"))
    Rq, Mq, rq, mq = (x / np.linalg.norm(x, axis=-1, keepdims=True) for x in (Rq, Mq, rq, mq))  # the evaluator keeps its references in half precision
    base, goal = align_root_positions(Rp, Rq, Mp, Mq)  # the evaluator's own alignment; the same fixed turn and shift moves all bodies
    turn = yaw(Mq[0]) - yaw(Rq[0])
    c, s = np.cos(turn), np.sin(turn)
    move = lambda x: np.stack((c * (x[..., 0] - Rp[0, 0]) - s * (x[..., 1] - Rp[0, 1]) + Mp[0, 0], s * (x[..., 0] - Rp[0, 0]) + c * (x[..., 1] - Rp[0, 1]) + Mp[0, 1], x[..., 2]), -1)
    assert np.abs(move(Rp) - base).max() < 1e-6, path
    p = move(rp)
    spin = np.array([np.cos(turn / 2), 0, 0, np.sin(turn / 2)])
    q = quat_mul(np.broadcast_to(spin, rq.shape), rq)
    gap = np.linalg.norm(p - mp, axis=-1)[:end]
    off = np.linalg.norm(base - goal, axis=-1)[:end]
    w = [names.index(n) for n in T.WRIST_BODY_NAMES]
    palm = lambda pos, quat: pos[:, w] + quat_rotate_numpy(quat[:, w], np.broadcast_to(PALM, (len(pos), 2, 3)))
    turnoff = (yaw(Rq[:end]) + turn - yaw(Mq[:end]) + np.pi) % (2 * np.pi) - np.pi
    return dict(progress=float(row["progress"]), base_m=off.mean(), base_end_m=off[-1], bodies_m=gap[:, T._indices_for_patterns(names, T.TRACKING_BODY_PATTERNS)].mean(),
                wrists_m=gap[:, w].mean(), palms_m=np.linalg.norm(palm(p, q) - palm(mp, mq), axis=-1)[:end].mean(), heading_rad=np.abs(turnoff).mean(),
                wrist_ori_rad=T._quat_angle_magnitude(quat_mul(quat_conjugate(mq[:end][:, w]), q[:end][:, w])).mean())


out, summary = Path(sys.argv[1]), {}
for split in ("locomotion", "manipulation", "ground", "dance"):
    table = out / split / "tracking_metrics.csv"
    if not table.exists():
        continue
    rows = []
    for r in csv.DictReader(table.open()):
        rows.append(dict(policy=r["policy"], motion=Path(r["trajectory_path"]).stem, **one(r["trajectory_path"], r)))
    with (out / split / "world_metrics.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys()); w.writeheader(); w.writerows(rows)
    for policy in dict.fromkeys(r["policy"] for r in rows):
        mine = [r for r in rows if r["policy"] == policy]
        summary.setdefault(policy, {})[split] = dict(count=len(mine), failed=sum(r["progress"] < 1 for r in mine),
                                                     **{k: float(np.mean([r[k] for r in mine])) for k in rows[0] if k not in ("policy", "motion")})
(out / "world_metrics.json").write_text(json.dumps(summary, indent=1) + "\n")
print("WORLD", json.dumps(summary))
