"""The benchmark of Xie, Wang, & Yue (cbwbt/evaluate.py) for any tracker on the G1.

    python -m gtrack.cbwbt_bench KIND:FOLDER --on valid_lafan,valid_everyday,valid_floor --out F.json [--seeds 0-5] [--tests sim,hard] [--workers 32]

As published: six draws per motion, at most 10 s. `sim` is the randomization of SuperMimic (foot friction, trunk mass centre, encoder offsets, a
start off the reference) with the tracker's own computing time as delay. `hard` is the `hardware` test (late, jittering and lost commands, weak
motors, friction in the joints, wrong masses, IMU askew, sloping floor, one shove). FINISHED: the torso stays within 0.25 m of the reference height
and does not tip away, both feet rise half as high as in the reference where it lifts both high, and the head is not on the floor for more than half of the run.

Differences, the same for every tracker: the slower computer of `hard` (1-3 x) is drawn per run and multiplies the measured time in place of a
preloaded clock; trackers with a world input get the measured base with the odometry error of `train` (sim) or `hard`; no payload and no repeated
shoves. `joint` is the RMS error over the joints, averaged over the run, and `world` the mean distance of the 14 tracked bodies.
"""
import argparse
import json
import multiprocessing as mp
import os
import time
from pathlib import Path

os.environ.setdefault("OMP_NUM_THREADS", "1")
import mujoco
import numpy as np

from cbwbt import evaluate, motion, plant, randomize as base, score, sensors

from . import clips, contract as C, episode, odometry
from .bench import motions, spans
from .trackers import make

_w = {}


def run(controller, tracker, nominal, ref, clip, seed, test, max_steps=500):
    """One run of a controller or of a tracker with its own gains (one of the two is None), as gtrack/trackers.py returns them."""
    rng = lambda salt: evaluate.rng_for(clip, seed, salt)
    model = nominal.__copy__()
    bias = base.plant(model, rng("official-plant-v1"))
    real = base.hardware(model, rng("hardware-v1"), ref.qpos[0, :2]) if test == "hard" else None
    motor, unit, age, lag, jitter = (real.motor, real.imu, real.age, real.latency, real.jitter) if real else (1., sensors.TRUE, 0, 0, 0)
    rise = real.rise if real else lambda xy: 0.
    who = tracker or controller
    if tracker is not None:
        tracker.drives(model, nominal)
    data, steps = mujoco.MjData(model), min(len(ref) - 1, max_steps)
    data.qpos[:], data.qvel[:] = ref.qpos[0], ref.qvel[0]
    base.start(model, data, rng("official-start-v1"))
    data.ctrl[:] = ref.qpos[0, 7:] - bias
    mujoco.mj_forward(model, data)
    ids, height = [model.body(n).id for n in plant.TRACKED], plant.height_threshold(nominal)
    imu = sensors.Stream(nominal, rng("sensor-v1"), ref.qpos[0, 3:7], offset=bias, tilt=base.GRAVITY, imu=unit, held=age)
    for _ in range(1 + age):
        imu.sample(data)
    odo = odometry.Odometry(odometry.HARD if real else odometry.Noise(), rng("odometry"))
    ee, link, fk, hist, push = rng("ee"), rng("link-v1"), mujoco.MjData(nominal), np.zeros((C.EE_HISTORY, 18)), rng("push-v1")
    push_at, way, computer = int(push.uniform(.25, .75) * steps), push.uniform(0, 2 * np.pi), rng("computer-v1")
    change, slow = int(computer.uniform(.25, .75) * steps), computer.uniform(1, 3) if real else 1.
    head, shadow, down, lift = evaluate.head_geom(nominal), mujoco.MjData(nominal), 0, np.zeros(2)
    due, issued, wall, rows, fail, arrives, blocked = [], [], [], [], None, 0, 0
    who.reset(None, ref.window(0, min(51, len(ref))))
    for k in range(steps):
        tick = 4 * k
        if k == change and real:
            slow = computer.uniform(1, 3)
        p, q = odo.read(data.qpos[:3].copy(), data.qpos[3:7].copy())
        if tick >= blocked:
            obs, at = imu.packet(k, np.array(issued).reshape(-1, model.nu)), np.minimum(k + C.ANCHOR_STEPS, len(ref) - 1)
            obs.anchor = C.anchor(p, q, ref.qpos[at, :3], ref.qpos[at, 3:7])
            fk.qpos[:3], fk.qpos[3:7], fk.qpos[7:] = 0, (1, 0, 0, 0), data.qpos[7:] + bias
            mujoco.mj_kinematics(nominal, fk)
            slots, pick = [ids[0], *(ids[w] for w in C.WRISTS)], [0, *C.WRISTS]
            obs.ee = C.ee_delta(fk.xpos[slots], fk.xquat[slots], ref.pos[k][pick], ref.quat[k][pick]) + np.r_[ee.uniform(-episode.EE_NOISE[0], episode.EE_NOISE[0], 6), ee.uniform(-episode.EE_NOISE[1], episode.EE_NOISE[1], 12)]
            hist = np.vstack((hist[1:], obs.ee))
            obs.ee_hist = hist.copy()
            view = ref.window(k, min(k + 51, len(ref)))
            begin = time.thread_time()
            target = np.asarray(who.act(obs, view), float).ravel()
            wall.append(time.thread_time() - begin)
            if target.shape != (model.nu,) or not np.isfinite(target).all():
                fail = "command"
                break
            late = int(np.ceil(slow * wall[-1] / .005))
            blocked = tick + late if late > 4 else 0
            arrives = max(arrives, tick + lag + late + (int(link.integers(0, jitter + 1)) if real else 0))
            if not real or link.random() >= base.LOST or not issued:
                due.append((arrives, target))
            if not issued:
                data.ctrl[:] = target - bias
            issued.append(target)
        if real and k == push_at:
            data.qvel[:2] += real.push * np.array([np.cos(way), np.sin(way)])
        for j in range(4):
            while due and due[0][0] <= tick + j:
                data.ctrl[:] = due.pop(0)[1] - bias
            plant.limit_speed(model, data, motor)
            mujoco.mj_step(model, data)
            imu.sample(data)
        mujoco.mj_forward(model, data)
        if not np.isfinite(data.qpos).all() or data.warning.number[mujoco.mjtWarning.mjWARN_BADQACC]:
            fail = "simulation"
            break
        body = motion.body_state(model, data, ids)
        body[0][:, 2] -= rise(data.qpos[:2])
        lift = np.maximum(lift, [body[0][evaluate.FEET, 2].min(), ref.pos[k + 1, evaluate.FEET, 2].min()])
        if head is not None:
            shadow.qpos[:] = ref.qpos[k + 1]
            mujoco.mj_kinematics(nominal, shadow)
            radius = nominal.geom_size[head, 0]
            down += data.geom_xpos[head, 2] - rise(data.geom_xpos[head, :2]) < radius + .005 and shadow.geom_xpos[head, 2] > radius + .05
        e = score.errors(data.qpos[7:], data.qvel[6:], body, ref, k + 1)
        own = episode.errors(data.qpos[7:], body, ref, k + 1)
        rows.append([np.degrees(e["joint_position_rad"]), 100 * e["body_position_m"], own[0], own[3], own[4], own[2]])
        if score.failed(body, ref, k + 1, height):
            fail = "fell"
            break
    m = np.mean(rows, 0) if rows else np.full(6, np.nan)
    finished = fail is None and (lift[1] < .4 or lift[0] >= .5 * lift[1]) and down <= .5 * steps
    return dict(clip=Path(clip).name, seed=seed, test=test, finished=bool(finished), fail=fail, steps=len(rows), planned=steps, **dict(zip(("joint", "world", "root_xy", "palm_world", "palm_local", "yaw"), map(float, m))),
                end_root_xy=float(np.mean([r[2] for r in rows[-50:]])) if rows else float("nan"), ms50=1e3 * float(np.median(wall)), ms99=1e3 * float(np.quantile(wall, .99)), ms_max=1e3 * float(np.max(wall)))


def _init(who):
    _w["model"] = plant.build()
    _w["controller"], _w["tracker"] = make(who)


def _run(job):
    path, group, seed, test = job
    try:
        r = run(_w["controller"], _w["tracker"], _w["model"], clips.load(path), path, seed, test)
    except Exception as e:  # a crash is a failed run, reported as such
        r = dict(clip=Path(path).name, seed=seed, test=test, finished=False, fail=f"crash {type(e).__name__}: {e}"[:200], steps=0, planned=1)
    return dict(r, set=group)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("who", metavar="KIND:FOLDER")
    p.add_argument("--on", default="test_lafan,test_everyday,test_floor,test_cartwheel")
    p.add_argument("--seeds", default="0-5")
    p.add_argument("--tests", default="sim,hard")
    p.add_argument("--workers", type=int, default=os.cpu_count())
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    jobs = [(c, g, s, t) for t in a.tests.split(",") for s in spans(a.seeds) for c, g in motions(a.on)]
    make(a.who)  # compile once, before the workers start
    with mp.get_context("spawn").Pool(min(a.workers, len(jobs)), _init, (a.who,)) as pool:
        rows = sorted(pool.imap_unordered(_run, jobs), key=lambda r: (r["test"], r["set"], r["clip"], r["seed"]))
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(dict(who=a.who, rows=rows)))
    for t in a.tests.split(","):
        for s in sorted({r["set"] for r in rows}):
            q = [r for r in rows if r["set"] == s and r["test"] == t]
            ran = [r for r in q if r["steps"]]
            mean = lambda k: sum(r[k] for r in ran) / max(1, len(ran))
            crash = next((r["fail"] for r in q if str(r["fail"]).startswith("crash")), "")
            print(f"{t:4s} {s:18s} finished {sum(r['finished'] for r in q):3d}/{len(q):<3d} world {mean('world'):5.1f} cm  base {mean('root_xy'):5.1f}"
                  f"  palms {mean('palm_world'):5.1f}  joint {mean('joint'):5.2f} deg  ms {mean('ms50'):.2f} {crash}")


if __name__ == "__main__":
    main()
