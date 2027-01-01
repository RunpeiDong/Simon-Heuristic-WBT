"""Motions of other sources as qpos at 50 Hz, and warnings about what is probably wrong with them.

Formats, recognized by themselves:
    .npz    `qpos` [T, 36] (pelvis xyz in m, quaternion wxyz, 29 joints in rad, order of robot.json) and `fps`
    .csv    36 numbers per line without a header, as the LAFAN1 Retargeting Dataset for the G1: xyz in m, quaternion xyzw, joints in rad, 30 fps
    .csv    with a header that starts with Frame, as the G1 files of BONES-SEED: xyz in cm, Euler angles and joints in degrees, 120 fps
"""
from pathlib import Path

import numpy as np

from cbwbt import plant

ISAAC = np.array([0, 6, 12, 1, 7, 13, 2, 8, 14, 3, 9, 15, 22, 4, 10, 16, 23, 5, 11, 17, 24, 18, 25, 19, 26, 20, 27, 21, 28])  # joints breadth first, as Isaac Lab


def resample(q, fps):
    """qpos at 50 Hz: linear, the quaternion along the sphere. The last frame stays the last one."""
    if fps == 50:
        return q.copy()
    t = np.linspace(0, len(q) - 1, int((len(q) - 1) * 50 / fps + 1e-9) + 1)
    i = np.minimum(t.astype(int), len(q) - 2)
    u = (t - i)[:, None]
    out = (1 - u) * q[i] + u * q[i + 1]
    a, b = q[i, 3:7], q[i + 1, 3:7]
    dot = (a * b).sum(1, keepdims=True)
    angle = np.arccos(np.minimum(np.abs(dot), 1))
    share = lambda s: np.where(angle > 1e-6, np.sin(s * angle) / np.maximum(np.sin(angle), 1e-12), s)
    out[:, 3:7] = share(1 - u) * a + share(u) * np.where(dot < 0, -b, b)
    return out


def from_euler(degrees):
    """Quaternion wxyz of turns about the fixed axes x, then y, then z."""
    (cx, cy, cz), (sx, sy, sz) = np.cos(np.deg2rad(degrees) / 2).T, np.sin(np.deg2rad(degrees) / 2).T
    return np.stack([cx * cy * cz + sx * sy * sz, sx * cy * cz - cx * sy * sz, cx * sy * cz + sx * cy * sz, cx * cy * sz - sx * sy * cz], 1)


def read(path, fps=None):
    """(qpos as in the file, frames per second)"""
    path = Path(path)
    if path.suffix == ".npz":
        with np.load(path, allow_pickle=False) as d:
            if "qpos" not in d.files:
                raise SystemExit(f"{path}: no array `qpos`, only {', '.join(d.files)}")
            q, fps = d["qpos"].astype(float), fps or (float(np.ravel(d["fps"])[0]) if "fps" in d.files else 50)
    elif path.suffix == ".csv":
        with path.open() as f:
            named = f.readline().startswith("Frame")
        x = np.loadtxt(path, delimiter=",", skiprows=int(named), ndmin=2)
        if named:
            q, fps = np.concatenate((x[:, 1:4] / 100, from_euler(x[:, 4:7]), np.deg2rad(x[:, 7:])), 1), fps or 120
        else:
            q, fps = np.concatenate((x[:, :3], x[:, [6, 3, 4, 5]], x[:, 7:]), 1), fps or 30
    else:
        raise SystemExit(f"{path}: .npz or .csv")
    if q.ndim != 2 or q.shape[1] != 36 or len(q) < 2 or not np.isfinite(q).all():
        raise SystemExit(f"{path}: {q.shape} numbers, expected [T, 36] finite ones: pelvis xyz, quaternion, 29 joints")
    return q, float(fps)


def tilt(quat):
    """Angle between the pelvis's z axis and the vertical, degrees."""
    return np.degrees(np.arccos(np.clip(1 - 2 * (quat[:, 1] ** 2 + quat[:, 2] ** 2), -1, 1)))


def jumps(q, fps, base=8., joint=plant.SPEED, turn=26.):
    """Frames k after which the pelvis is faster than `base` m/s, a joint faster than `joint` rad/s or the pelvis turns faster than `turn` rad/s."""
    u = q[:, 3:7] / np.linalg.norm(q[:, 3:7], axis=1, keepdims=True)
    return np.flatnonzero((np.linalg.norm(np.diff(q[:, :3], axis=0), axis=1) * fps > base) | (np.abs(np.diff(q[:, 7:], axis=0)) * fps > joint).any(1)
                          | (2 * np.arccos(np.clip(np.abs((u[1:] * u[:-1]).sum(1)), 0, 1)) * fps > turn))


def broken_end(q, fps, **limits):
    """The last good frame if the motion jumps within its last 0.1 s, else None. Such frames often belong to the next clip of a recording."""
    late = [k for k in jumps(q, fps, **limits) if len(q) - 1 - k <= .1 * fps + 1e-9]
    return int(late[0]) if late else None


def hold_end(q, fps, **limits):
    """q with the frames after a jump at its end replaced by the last good one. The length stays."""
    k, q = broken_end(q, fps, **limits), q.copy()
    if k is not None:
        q[k + 1:] = q[k]
    return q


def warnings(q, fps):
    """What looks wrong in qpos [T, 36] at `fps`, in words."""
    out, joints, (lo, hi) = [], q[:, 7:], np.array([j["range"] for j in plant.TABLE["joints"]]).T
    beyond = lambda x: np.maximum(np.maximum(x - hi, lo - x), 0)
    norm = np.linalg.norm(q[:, 3:7], axis=1)
    if abs(norm - 1).max() > .01:
        out.append(f"the quaternion's length goes from {norm.min():.2f} to {norm.max():.2f} instead of 1: are columns 3 to 6 the quaternion?")
    if np.median(tilt(q[:, 3:7])) > 60 and np.median(tilt(q[:, [6, 3, 4, 5]])) < 30:
        out.append("the robot lies on its side or head most of the time, but would stand if the quaternion were x, y, z, w: expected is w, x, y, z")
    if abs(joints).max() > 7:
        out.append(f"a joint reaches {abs(joints).max():.0f}: degrees? Expected are radians")
    elif beyond(joints).sum() > 1 and beyond(joints[:, np.argsort(ISAAC)]).sum() < .2 * beyond(joints).sum():
        out.append("the joints fit their ranges far better in the order of Isaac Lab (breadth first): expected is that of robot.json, left leg, right leg, waist, left arm, right arm")
    for j in np.flatnonzero(beyond(joints).max(0) > .02):
        out.append(f"{plant.JOINTS[j]} goes {np.degrees(beyond(joints)[:, j].max()):.0f} deg beyond its range in {(beyond(joints)[:, j] > .02).mean():.0%} of the frames: it will be cut")
    if not .2 < np.median(q[:, 2]) < 1.2:
        out.append(f"the pelvis is {np.median(q[:, 2]):.2f} high (median): metres, z up?")
    speed = np.abs(np.diff(joints, axis=0)) * fps / plant.SPEED
    for k in np.flatnonzero(speed.max(1) > 1)[:3]:
        out.append(f"at {k / fps:.2f} s {plant.JOINTS[int(speed[k].argmax())]} moves at {speed[k].max():.1f} times its top speed: a jump in the motion, or another frame rate than {fps:g}")
    move = np.linalg.norm(np.diff(q[:, :3], axis=0), axis=1) * fps
    if move.max() > 8:
        out.append(f"at {move.argmax() / fps:.2f} s the pelvis moves at {move.max():.0f} m/s: a jump in the motion, or another frame rate than {fps:g}")
    turn = np.degrees(2 * np.arccos(np.clip(np.abs((q[1:, 3:7] * q[:-1, 3:7]).sum(1)) / (norm[1:] * norm[:-1]), 0, 1))) * fps
    if turn.max() > np.degrees(26):
        out.append(f"at {turn.argmax() / fps:.2f} s the pelvis turns at {turn.max():.0f} deg/s: a jump in the motion, or a wrong order of the quaternion")
    return out


def prepare(q, fps, model):
    """qpos at 50 Hz that the tracker can take: joints inside their ranges, start at x = y = 0, lowest 2 % of the frames on the floor.
    Returns it and the height by which it was moved, m."""
    from .prepare import lowest
    q = q.copy()
    q[:, 3:7] /= np.linalg.norm(q[:, 3:7], axis=1, keepdims=True)
    q = resample(q, fps)
    lo, hi = np.array([j["range"] for j in plant.TABLE["joints"]]).T
    q[:, 7:] = np.clip(q[:, 7:], lo, hi)
    shift = -float(np.quantile(lowest(q, model), .02))
    q[:, 2] += shift
    q[:, :2] -= q[0, :2]
    return q, shift
