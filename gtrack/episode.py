"""One run in the referee: the plant of cbwbt/ (motor curves, joint stops, 5 ms steps) with the inputs of contract.py and global scores.

A controller gets, every 20 ms, `act(obs, preview)`:
    obs.gyro, accel, quat, joint_pos, joint_vel   sensor rows of 5 ms since the last call (cbwbt/sensors.py)
    obs.issued, obs.step                          its own targets so far
    obs.anchor [55], obs.ee [18], obs.ee_hist [5, 18]   global delta of the base, and the EE delta with its history
    preview                                       the reference from now to 1 s ahead
No position, velocity, friction, payload or delay is given. The global delta contains the odometry's error (odometry.py).

A run is a SUCCESS if the robot does not fall (the rule of cbwbt/score.py: torso height within 0.25 m, no tilt away) and its pelvis never leaves the
reference by more than 0.5 m on the ground (0.75 m while the reference pelvis is below 0.5 m, 1.2 m in the condition `push`).
"""
import hashlib
import time
from pathlib import Path
from types import SimpleNamespace

import mujoco
import numpy as np

from cbwbt import motion, plant, randomize as base, score, sensors

from . import contract as C, odometry, randomize

MAX_STEPS = 500
EE_NOISE = .02, .10     # half widths of the noise on the EE delta: m and rot6d
COMPUTE = 1             # 5 ms ticks that a command is late through computing, fixed so that runs repeat exactly (`realtime` measures it)
AWAY, AWAY_LOW, LOW = .5, .75, .5
AWAY_PUSH = 1.2         # `push`: a strong shove moves the robot, it has to come back
HEAD = "root_xy_cm root_z_cm yaw_deg ee_global_cm ee_local_cm ee_rot_deg joint_deg body_global_cm body_local_cm jerk".split()


def stream(clip, seed):
    name = Path(clip).name
    return lambda salt: np.random.default_rng(int.from_bytes(hashlib.sha256(f"gtrack:{salt}:{name}:{seed}".encode()).digest()[:8], "little"))


def errors(q, body, ref, k):
    p, r = body[0], body[1]
    rp, rq = ref.pos[k], ref.quat[k]
    palm = p[C.WRISTS] + C.rotate(r[C.WRISTS], C.PALM)
    goal = rp[C.WRISTS] + C.rotate(rq[C.WRISTS], C.PALM)
    back = lambda q0, v: C.rotate(np.broadcast_to(C.conj(q0), (len(v), 4)), v)
    d = back(r[0], palm - p[0]) - back(rq[0], goal - rp[0])
    local = back(r[0], p - p[0]) - back(rq[0], rp - rp[0])
    n = lambda x: float(np.linalg.norm(x, axis=-1).mean())
    return [100 * float(np.linalg.norm(p[0, :2] - rp[0, :2])), 100 * abs(p[0, 2] - rp[0, 2]), np.degrees(abs(float(C.wrap(C.yaw(r[0]) - C.yaw(rq[0]))))),
            100 * n(palm - goal), 100 * n(d), float(np.degrees(score.angle(r[C.WRISTS], rq[C.WRISTS]).mean())),
            float(np.degrees(np.abs(q - ref.qpos[k, 7:]).mean())), 100 * n(p - rp), 100 * n(local)]


def run(controller, nominal, ref, clip, seed=0, condition="train", realtime=False, trace=False, max_steps=MAX_STEPS, tracker=None):
    """`tracker`: a tracker of gtrack/trackers.py with its own drive gains, instead of a controller folder; it gets the same observations."""
    rngs = stream(clip, seed)
    r = randomize.draw(nominal, ref, condition, rngs)
    model, data = r.model, mujoco.MjData(r.model)
    if tracker is not None:
        tracker.drives(model, nominal)
    data.qpos[:], data.qvel[:] = ref.qpos[0], ref.qvel[0]
    if r.start:
        base.start(model, data, rngs("start"))
    data.ctrl[:] = ref.qpos[0, 7:] - r.bias
    mujoco.mj_forward(model, data)
    ids = [model.body(n).id for n in plant.TRACKED]
    steps = min(len(ref) - 1, max_steps)
    height = plant.height_threshold(nominal)
    imu = sensors.Stream(nominal, rngs("sensor"), ref.qpos[0, 3:7], offset=r.bias, tilt=r.tilt, imu=r.imu, held=r.age)
    for _ in range(1 + r.age):
        imu.sample(data)
    odo, ee_rng, link = odometry.Odometry(r.noise, rngs("odometry")) if r.noise else None, rngs("ee"), rngs("link")
    fk, hist = mujoco.MjData(nominal), np.zeros((C.EE_HISTORY, 18))
    due, issued, wall, rows, log, fail, arrives, blocked = [], [], [], [], [], None, 0, 0
    pushes = dict(r.pushes)
    before = None

    def observe(k):
        nonlocal hist
        obs = imu.packet(k, np.array(issued).reshape(-1, model.nu))
        p, q = data.qpos[:3].copy(), data.qpos[3:7].copy()
        if odo:
            p, q = odo.read(p, q)
        at = np.minimum(k + C.ANCHOR_STEPS, len(ref) - 1)
        obs.anchor = C.anchor(p, q, ref.qpos[at, :3], ref.qpos[at, 3:7])
        # The EE delta comes from the encoders: forward kinematics of the nominal arm.
        fk.qpos[:3], fk.qpos[3:7], fk.qpos[7:] = 0, (1, 0, 0, 0), data.qpos[7:] + r.bias
        mujoco.mj_kinematics(nominal, fk)
        slots = [ids[0], *(ids[w] for w in C.WRISTS)]
        obs.ee = C.ee_delta(fk.xpos[slots], fk.xquat[slots], ref.pos[k][[0, *C.WRISTS]], ref.quat[k][[0, *C.WRISTS]])
        if condition != "clean":
            obs.ee = obs.ee + np.r_[ee_rng.uniform(-EE_NOISE[0], EE_NOISE[0], 6), ee_rng.uniform(-EE_NOISE[1], EE_NOISE[1], 12)]
        hist = np.vstack((hist[1:], obs.ee))
        obs.ee_hist = hist.copy()
        return obs

    controller = controller if tracker is None else tracker
    controller.reset(None, ref.window(0, min(51, len(ref))))
    for k in range(steps):
        tick = 4 * k
        obs, view = observe(k), ref.window(k, min(k + 51, len(ref)))
        if tick >= blocked:
            begin = time.thread_time()
            target = np.asarray(controller.act(obs, view), float).ravel()
            wall.append(time.thread_time() - begin)
            if target.shape != (model.nu,) or not np.isfinite(target).all():
                fail = "command"
                break
            late = int(np.ceil(wall[-1] / .005)) if realtime else COMPUTE
            blocked = tick + late if late > 4 else 0
            arrives = max(arrives, tick + r.latency + late + int(link.integers(0, r.jitter + 1)))
            if link.random() >= r.lost or not issued:
                due.append((arrives, target))
            if not issued:
                data.ctrl[:] = target - r.bias
            issued.append(target)
        if k in pushes:
            data.qvel[:6] += pushes[k]
        for j in range(4):
            while due and due[0][0] <= tick + j:
                data.ctrl[:] = due.pop(0)[1] - r.bias
            if r.forces:
                data.xfrc_applied[:] = 0
                for first, last, b, force in r.forces:
                    if first <= tick + j < last:
                        data.xfrc_applied[b, :2] = force
            if tracker is None:
                plant.limit_speed(model, data, r.motor)
                mujoco.mj_step(model, data)
            else:
                tracker.advance(model, data, r.motor)
            imu.sample(data)
        mujoco.mj_forward(model, data)
        if not np.isfinite(data.qpos).all() or data.warning.number[mujoco.mjtWarning.mjWARN_BADQACC]:
            fail = "simulation"
            break
        body = motion.body_state(model, data, ids)
        body[0][:, 2] -= r.rise(data.qpos[:2])
        e = errors(data.qpos[7:], body, ref, k + 1)
        v = data.qvel[6:].copy()
        rows.append(e + [float(np.abs(v - before).mean() / .02) if before is not None else 0.])
        before = v
        if trace:
            log.append((data.qpos.copy(), data.ctrl.copy(), obs.anchor.copy()))
        if score.failed(body, ref, k + 1, height):
            fail = "fell"
        elif e[0] > 100 * (max(AWAY_PUSH, AWAY) if condition == "push" else AWAY_LOW if ref.qpos[k + 1, 2] < LOW else AWAY):
            fail = "away"
        if fail:
            break
    rows = np.array(rows) if rows else np.full((1, len(HEAD)), np.nan)
    ms = 1e3 * np.array(wall)
    out = dict(clip=Path(clip).name, seed=seed, condition=condition, success=fail is None, fail=fail, steps=len(rows), planned=steps,
               **{h: float(x) for h, x in zip(HEAD, rows.mean(0))}, **{"end_" + h: float(x) for h, x in zip(HEAD[:5], rows[-50:].mean(0))},
               ms50=float(np.median(ms)), ms_max=float(ms.max()), faults=int(getattr(getattr(controller, "planner", None), "faults", 0)))
    return (out, log) if trace else out
