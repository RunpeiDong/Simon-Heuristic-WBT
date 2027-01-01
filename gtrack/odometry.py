"""What the robot believes its pelvis pose is: the truth, corrupted as a LiDAR-inertial odometry corrupts it. All values are settings of this benchmark.

Per run: constant offsets of place, heading and tilt, an offset of the height, and random walks. In addition corrections that are not locked to the
control loop: e_k = keep e_{k-1} + step t3 / sqrt(3) with heavy tails, held until the next one, white noise, and readings that are some steps old.
"""
from dataclasses import dataclass

import numpy as np

from .contract import mul


@dataclass(frozen=True)
class Noise:
    bias_xy: float = .02                   # m, std per axis and episode
    bias_yaw: float = np.deg2rad(1.)       # rad, std
    bias_tilt: float = np.deg2rad(.5)      # rad, std, roll and pitch
    height: tuple = (-.10, .03)            # m, uniform per episode
    walk_xy: float = .005                  # m per sqrt(s)
    walk_yaw: float = np.deg2rad(.2)       # rad per sqrt(s)
    walk_z: float = .002                   # m per sqrt(s)
    rate: float = 10.3                     # Hz, corrections
    step: tuple = (.004, .012)             # m, scale of a correction, uniform per episode
    keep: float = .3                       # share of the previous correction's error that remains
    white: tuple = (.0007, .001)           # m per 20 ms
    age: tuple = (0, 2)                    # control steps of 20 ms that the reading is old


HARD = Noise(bias_xy=.03, bias_yaw=np.deg2rad(1.5), step=(.008, .016), age=(1, 3), walk_xy=.01, walk_yaw=np.deg2rad(.3))


class Odometry:
    """`read` once per control step with the true pelvis pose; returns the measured one."""

    def __init__(self, noise, rng):
        n = self.n = noise
        self.rng, self.k = rng, 0
        self.xyz = np.r_[rng.normal(0, n.bias_xy, 2), rng.uniform(*n.height)]
        self.angles = np.r_[rng.normal(0, n.bias_tilt, 2), rng.normal(0, n.bias_yaw)]
        self.step, self.white = rng.uniform(*n.step), rng.uniform(*n.white)
        self.age, self.phase = int(rng.integers(n.age[0], n.age[1] + 1)), rng.uniform(0, 1 / n.rate)
        self.held, self.count, self.past = np.zeros(3), 0, []

    def read(self, p, q):
        n, r = self.n, self.rng
        if self.k:
            dt = np.sqrt(.02)
            self.xyz += r.normal(size=3) * dt * [n.walk_xy, n.walk_xy, n.walk_z]
            self.angles[2] += r.normal() * dt * n.walk_yaw
        count = int((self.k * .02 + self.phase) * n.rate)
        while self.count < count:
            self.count += 1
            self.held = n.keep * self.held + self.step * r.standard_t(3, 3) / np.sqrt(3)
        self.k += 1
        self.past.append((np.array(p, float), np.array(q, float)))
        self.past = self.past[-1 - self.age:]
        p, q = self.past[0]
        a = self.angles / 2
        about = lambda axis, x: np.array([np.cos(x), *(np.sin(x) * np.eye(3)[axis])])
        q = mul(mul(about(2, a[2]), q), mul(about(1, a[1]), about(0, a[0])))
        return p + self.xyz + self.held + self.white * r.normal(size=3), q
