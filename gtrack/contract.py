"""The inputs that tell the program where the robot is in the world. Quaternions are wxyz.

anchor (55): reference pelvis at 0, 0.1, ..., 0.4 s against the MEASURED pelvis (odometry):
    [height 5: z_ref - z | pose 20: (dx, dy, sin dyaw, cos dyaw) in the robot's heading frame | rotation 30: first two columns of R^T R_ref]
ee (18): palm poses of the robot minus those of the reference, each in its own pelvis frame: [dp_L, dp_R, rot6_L, rot6_R]
ee_hist (5, 18): the last five ee vectors, oldest first, zeros after a reset
"""
import numpy as np

ANCHOR_STEPS = np.array([0, 5, 10, 15, 20])
EE_HISTORY = 5
PALM = np.array([[.0415, .003, 0.], [.0415, -.003, 0.]])  # palm point in the wrist-yaw frame, left and right
WRISTS = [10, 13]  # slots of the wrist-yaw links among the 14 tracked bodies


def conj(q):
    return q * np.array([1., -1, -1, -1])


def mul(a, b):
    w, v, s, u = a[..., :1], a[..., 1:], b[..., :1], b[..., 1:]
    return np.concatenate((w * s - (v * u).sum(-1, keepdims=True), w * u + s * v + np.cross(v, u)), -1)


def rotate(q, v):
    t = 2 * np.cross(q[..., 1:], v)
    return v + q[..., :1] * t + np.cross(q[..., 1:], t)


def yaw(q):
    w, x, y, z = np.moveaxis(np.asarray(q, float), -1, 0)
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def matrix(q):
    w, x, y, z = np.moveaxis(np.asarray(q, float), -1, 0)
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z),
                     2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1).reshape(*w.shape, 3, 3)


def anchor(p, q, ref_p, ref_q):
    """Measured pelvis p [3], q [4]; reference pelvis at the five look-ahead frames ref_p [5, 3], ref_q [5, 4]."""
    psi = yaw(q)
    c, s = np.cos(psi), np.sin(psi)
    d, turn = ref_p - p, wrap(yaw(ref_q) - psi)
    pose = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], np.sin(turn), np.cos(turn)], -1)
    R = matrix(mul(np.broadcast_to(conj(q), ref_q.shape), ref_q))
    return np.concatenate([d[:, 2], pose.ravel(), np.concatenate([R[:, :, 0], R[:, :, 1]], -1).ravel()])


def measured_base(a, ref_p0, ref_q0):
    """Inverse of `anchor`: the measured pelvis (x, y, z, yaw) from the global delta and the reference at the present frame."""
    psi = float(yaw(ref_q0) - np.arctan2(a[7], a[8]))
    c, s = np.cos(psi), np.sin(psi)
    return np.array([ref_p0[0] - c * a[5] + s * a[6], ref_p0[1] - s * a[5] - c * a[6], ref_p0[2] - a[0], float(wrap(psi))])


def palms(p, q):
    """Palm poses in the pelvis frame from pelvis and wrist poses: p [3, 3], q [3, 4], pelvis first."""
    w, wq = p[1:] + rotate(q[1:], PALM), q[1:]
    back = np.broadcast_to(conj(q[0]), (2, 4))
    return rotate(back, w - p[0]), mul(back, wq)


def ee_delta(p, q, ref_p, ref_q):
    """Robot and reference (pelvis, left wrist, right wrist) poses, [3, 3] and [3, 4] each."""
    (a, qa), (b, qb) = palms(p, q), palms(ref_p, ref_q)
    R = matrix(mul(conj(qa), qb))
    return np.concatenate([(a - b).ravel(), R[:, :, :2].ravel()])
