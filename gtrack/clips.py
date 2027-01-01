"""Motions as references of the referee, at 50 Hz.

Only root pose and joint angles are taken from a file; body poses and all velocities come from the referee's own model, so that every
tracker sees one consistent reference whatever convention a source used for velocities.

A motion is named by
    a path to an .npz with `qpos` [T, 36] at 50 Hz: pelvis xyz (m), quaternion wxyz, 29 joint angles (rad) in the order of robot.json
    a path to a clip written by gtrack/prepare.py, or to one in the format of cbwbt/motion.py (examples/example_g1.npz)
    bones_N, motion number N of BONES-SEED in the store data/bones
"""
from pathlib import Path

import mujoco
import numpy as np

from cbwbt import motion, plant

HOME = Path(__file__).resolve().parents[1]
STORE = HOME / "data/bones"
_store = {}


def build_reference(qpos, model, data=None):
    data = data or mujoco.MjData(model)
    n, ids = len(qpos), [model.body(b).id for b in plant.TRACKED]
    qpos = qpos.copy()
    qpos[:, 3:7] /= np.linalg.norm(qpos[:, 3:7], axis=1, keepdims=True)
    qvel = np.zeros((n, model.nv))
    for k in range(n):
        lo, hi = max(k - 1, 0), min(k + 1, n - 1)
        if hi > lo:
            mujoco.mj_differentiatePos(model, qvel[k], .02 * (hi - lo), qpos[lo], qpos[hi])
    out = [np.empty((n, 14, k)) for k in (3, 4, 3, 3)]
    for k in range(n):
        data.qpos[:], data.qvel[:] = qpos[k], qvel[k]
        for f in (mujoco.mj_kinematics, mujoco.mj_comPos, mujoco.mj_comVel):
            f(model, data)
        for field, value in zip(out, motion.body_state(model, data, ids)):
            field[k] = value
    return motion.Reference(qpos, qvel, *out)


def catalogue():
    """Rows of data/bones/catalog.tsv: number, first frame in the store, raw frames, frames, 1 if standard, path in the archive."""
    return [r.split("\t") for r in (STORE / "catalog.tsv").read_text().splitlines()[1:]]


def standard():
    """Numbers of the 129,514 standard motions of BONES-SEED, the selection of MimicNow."""
    return [int(r[0]) for r in catalogue() if r[4] == "1"]


def reserved(*kinds):
    """Numbers of the BONES-SEED motions in the lists sets/KIND_*.txt: `reserved("test")` must never be practised on."""
    held = {x for k in kinds for f in (HOME / "sets").glob(f"{k}_*.txt") for x in f.read_text().split()}
    return {int(r[0]) for r in catalogue() if Path(r[5]).stem in held}


def bones(number, raw=False):
    """qpos at 50 Hz of a motion of BONES-SEED, by its number in the sorted catalogue (the numbering of MimicNow and heuristic-humanoid).

    Unless `raw`, the clip is moved up or down by at most 12 cm so that the lowest 2 % of its frames touch the floor, and joints beyond
    their stops are put on them: the same rule for every tracker."""
    if not _store:
        rows, shift = catalogue(), STORE / "shift.npy"
        shifts = np.load(shift) if shift.exists() else np.zeros(len(rows))
        _store.update(rows={int(r[0]): (int(r[1]), int(r[3]), float(h)) for r, h in zip(rows, shifts)},
                      q=np.memmap(STORE / "qpos.f32", mode="r", dtype="<f4").reshape(-1, 36))
    start, n, shift = _store["rows"][number]
    q = np.array(_store["q"][start:start + n], float)
    if raw:
        return q
    q[:, 2] += shift
    q[:, :2] -= q[0, :2]
    lo, hi = np.array([j["range"] for j in plant.TABLE["joints"]]).T
    q[:, 7:] = np.clip(q[:, 7:], lo, hi)
    return q


def load(path, model=None):
    name = Path(path).name
    if name.startswith("bones_"):
        return build_reference(bones(int(name[6:].removesuffix(".npz"))), model or plant.build())
    with np.load(path, allow_pickle=False) as d:
        if "gtrack_qpos" in d.files:
            return motion.Reference(*(d[k].astype(float) for k in ("gtrack_qpos", "qvel", "pos", "quat", "lin", "ang")))
        if "qpos" in d.files:
            if float(np.ravel(d["fps"])[0] if "fps" in d.files else 50) != 50:
                raise ValueError(f"{path}: motions must be sampled at 50 Hz")
            return build_reference(d["qpos"].astype(float), model or plant.build())
    return build_reference(motion.load(path).qpos, model or plant.build())


def save(path, qpos, model, data=None):
    """Write a clip with its reference worked out, which `load` only has to read."""
    r = build_reference(qpos, model, data)
    np.savez(path, gtrack_qpos=r.qpos, qvel=r.qvel.astype(np.float32), pos=r.pos.astype(np.float32), quat=r.quat,
             lin=r.lin.astype(np.float32), ang=r.ang.astype(np.float32))
