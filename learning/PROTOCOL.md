# Learning a global tracker as a program: protocol for the sessions

[README](../README.md) · [Method](../docs/method.md)

**Goal.** One program (C + a little Python, no neural network, no stored motion) that makes the Unitree G1 follow any reference motion **in the
world**: base and palms where the reference says, not only the right posture. The first run started from [the program of Fengze Xie, Yuyang Wang, Yisong Yue](https://fxxie2.github.io/cbwbt_blog/)
(extended Kalman filter + iLQR over 0.32 s + rules), which has no position input and drifts by 15-20 cm. Ours gets the inputs of HERO-S:

| input | content |
|---|---|
| `obs.anchor` [55] | global delta: reference pelvis at 0, 0.1 .. 0.4 s against the **measured** pelvis: height 5, (dx, dy, sin, cos) x 5 in the heading frame, rotation 30 |
| `obs.ee` [18], `obs.ee_hist` [5, 18] | EE delta: palms minus reference palms, each in its own pelvis frame, and its last five values |
| `obs.gyro, accel, quat, joint_pos, joint_vel, issued` | encoders and one IMU every 5 ms, own past targets |
| `preview` | the reference from now to 1 s ahead |

Hidden: friction, mass centre, link masses, payload in the palms (up to 1.5 kg), drive gains, encoder offsets, delay, shoves every 4-6 s, and the error
of the measured base (`gtrack/odometry.py`: bias 2 cm and 1 deg, height off by -10..+3 cm, 10 Hz corrections with heavy tails, 0-40 ms old).
The conditions are `train` (all of this), `hard` (also late and lost commands, weak motors, a sloping floor), `clean` (nothing of it) and `push`: as `train`, but each
shove is a force on the trunk or the pelvis for 0.1 to 0.2 s, 20 to 70 N s, from any side, the first after 0.6 to 2 s, then every 4 to 6 s. There the robot may be moved by up to 1.2 m and has to come back.
`gtrack/`, `cbwbt/` and `robots/` are the **referee: read them, never change them**. The gate compares their hashes with those of the start of the run.

**Score** (`loss` in `gtrack/bench.py`, lower is better): a failed run costs 1. A run fails if the robot falls or its pelvis is more than 0.5 m from the
reference (0.75 m when the reference is low). A finished run costs, in the WORLD frame, 0.4 palm position + 0.3 base position + 0.1 position of the 14
bodies + 0.05 heading + 0.05 palm orientation, and 0.1 joint angles (the motion should still look like the reference). Palm error in the pelvis frame is
printed for information. Staying up counts most.

**Code.** `sessions/sK/work/`: `plan.c` (planner and rules), `estimator.c` (filter), `controller.py` (inputs), `robot.h`. At most 180 KB. Must run on one
core in about 1-3 ms a step; a step may never need 15 ms. Nothing may depend on the name or source of a motion.

**Work in rounds** (as SIMON does):
1. *Inspect* failed or costly runs of your practice motions (`eval` lists them, `trace` shows one run over time).
2. *Cluster* them by mechanism, take the largest cluster without a tried remedy. Read `shared/EXPERIENCE.jsonl` and `SKILL_LIBRARY.json` first.
3. *State* a hypothesis with a number that it predicts.
4. *Edit* the program: a rule, a better model, a new term. Constants that matter become macros (`#ifndef NAME / #define NAME`), so that `tune` can set them.
5. *Test* with `eval` on your motions, `train`, `hard` and `push`, at least 2 seeds; look at every set, not only at the mean.
6. *Promote* when the paired interval on your motions lies below 0. The gate runs the validation motions and fresh random ones with fresh draws; only a win
   replaces the incumbent. If the incumbent moved on meanwhile: `rebase`, test again, promote. Promote small separate gains early, so that others build on them.
7. *Log* what you learned with `lesson`, also when it failed: mechanism, what was tried, numbers. Reusable code or methods with `skill`.
   Re-read the shared files at the start of every round: the others write there too.

**Rules.** Work only in your session folder and through `lab.py`. Do not touch other sessions, `arena/` or the referee. Never look for the test motions
(`sets/test_*`), and never run the validation lists outside the gate. No lookup tables of motions. Run at most two `lab.py` commands at once.
