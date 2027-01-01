"""What differs between a run and the nominal model. The controller is told none of it.

`train`  the randomization of SuperMimic that the program of Xie, Wang, & Yue was judged under (cbwbt/randomize.py: foot friction 0.3-1.2, trunk mass
         centre, encoder offsets, a start off the reference) plus this benchmark's own: drive gains
         +-15 %, link masses, a payload in the hands, up to one control step of delay, a shove every 4 to 6 s; and the measured base.
`hard`   the `hardware` test of the program of Xie, Wang, & Yue (late, jittering and lost commands, weak motors, dry friction, wrong masses, a tilted IMU, a sloping
         floor) plus payload, a shove every 4 to 6 s and a worse measured base.
`push`   as `train`, but the shoves are strong: a force on the trunk or the pelvis for 0.1 to 0.2 s, 20 to 70 N s, from any side, the first one
         after 0.6 to 2 s, then every 4 to 6 s.
`clean`  nominal model, exact start, exact base.
"""
from types import SimpleNamespace

import mujoco
import numpy as np

from cbwbt import randomize as base, sensors

from . import odometry
from .contract import PALM

GAIN = .85, 1.15                      # each drive's kp and kd
LINK = .85, 1.15                      # each body's mass and inertia
PAYLOAD, LOADED = 1.5, .5             # kg at most at each palm, and the share of hands that carry some
DELAY = 0, 4                          # 5 ms ticks: up to one control step
PUSH_EVERY = 4., 6.                   # s between two shoves
PUSH = np.array([.5, .5, .2, .52, .52, .78])  # m/s and rad/s, +-
STRONG = 20., 70.                     # N s, `push`: a horizontal force during STRONG_TICKS of 5 ms
STRONG_TICKS = 20, 40


def payload(model, rng):
    """Point masses in the palms."""
    for side, name in enumerate(("left_wrist_yaw_link", "right_wrist_yaw_link")):
        kg = rng.uniform(0, PAYLOAD) * (rng.random() < LOADED)
        b = model.body(name).id
        m0, c0 = model.body_mass[b], model.body_ipos[b].copy()
        at = PALM[side] + [.05, 0, 0]
        c = (m0 * c0 + kg * at) / (m0 + kg)
        gap = at - c0
        model.body_inertia[b] += m0 * kg / (m0 + kg) * np.array([gap @ gap] * 3) * .8  # close to the parallel-axis term
        model.body_mass[b], model.body_ipos[b] = m0 + kg, c


def draw(nominal, ref, condition, stream):
    """`stream(salt)` returns a generator that depends on clip, seed and salt. Returns the run's model and hidden values."""
    model = nominal.__copy__()
    r = SimpleNamespace(model=model, bias=np.zeros(nominal.nu), motor=1., imu=sensors.TRUE, age=0, latency=0, jitter=0, lost=0.,
                        rise=lambda xy: 0., pushes=[], forces=[], noise=None, tilt=0., start=False)
    if condition == "clean":
        return r
    r.bias, r.tilt, r.start = base.plant(model, stream("plant")), base.GRAVITY, True
    rng = stream("heros")  # only a name of the random stream: with another one every draw would change
    if condition in ("train", "push"):
        gain = rng.uniform(*GAIN, (2, model.nu))
        model.actuator_gainprm[:, 0] *= gain[0]
        model.actuator_biasprm[:, 1] *= gain[0]
        model.actuator_biasprm[:, 2] *= gain[1]
        scale = rng.uniform(*LINK, model.nbody)
        model.body_mass[:] *= scale
        model.body_inertia[:] *= scale[:, None]
        r.latency, r.noise = int(rng.integers(DELAY[0], DELAY[1] + 1)), odometry.Noise()
    elif condition == "hard":
        h = base.hardware(model, stream("hardware"), ref.qpos[0, :2])
        r.motor, r.imu, r.age, r.latency, r.jitter, r.lost, r.rise = h.motor, h.imu, h.age, h.latency, h.jitter, base.LOST, h.rise
        r.noise = odometry.HARD
    else:
        raise ValueError(condition)
    payload(model, rng)
    mujoco.mj_setConst(model, mujoco.MjData(model))
    t = rng.uniform(1., PUSH_EVERY[1])
    while t < 30:
        r.pushes.append((int(t * 50), rng.uniform(-PUSH, PUSH)))
        t += rng.uniform(*PUSH_EVERY)
    if condition == "push":  # (first tick, last tick, body, force in N)
        r.pushes, rng = [], stream("strong")
        t = rng.uniform(.6, 2.)
        while t < 30:
            first, n, way = int(t * 200), int(rng.integers(STRONG_TICKS[0], STRONG_TICKS[1] + 1)), rng.uniform(0, 2 * np.pi)
            body = model.body("torso_link" if rng.random() < .7 else "pelvis").id
            r.forces.append((first, first + n, body, rng.uniform(*STRONG) / (n * .005) * np.array([np.cos(way), np.sin(way)])))
            t += rng.uniform(*PUSH_EVERY)
    return r
