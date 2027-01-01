# The tracker

[README](../README.md) · [Minimal loop](../examples/minimal_loop.py) · [Your own motion](../examples/track_my_motion.py) · [Method](method.md)

A program that makes a Unitree G1 (29 joints) follow a reference motion **in the world**. Every 20 ms it reads encoders, one IMU, a measured base and the next second of the reference, and returns 29
joint targets. [`examples/minimal_loop.py`](../examples/minimal_loop.py) is a complete loop in plain MuJoCo; [`examples/track_my_motion.py`](../examples/track_my_motion.py) takes your own motion.

**Good for:** following retargeted human motion in simulation with base and palms at their places: walking, turning, dancing, reaching, crouching, getting up; a baseline that can be read; a start for your own changes.
**Not for:** other robots, objects and contact with them (it knows a load in the palms, no walls, chairs or steps), teleoperation without delay (it needs 1 s ahead), or a robot without a measured
position. It is weakest on sprints, high jumps, fast spins, and floors with friction below 0.45. Nothing has run on a real robot.

## Inputs: `act(obs, preview)`, every 20 ms

`R` = 1 row at the first call, 4 later (one per 5 ms, oldest first); 4 more for every control step that was skipped.

| Name | Shape | Unit | Frame and order | If it is missing |
|---|---|---|---|---|
| `obs.anchor` | [55] | m, sin/cos, - | global delta of the base from `contract.anchor`: reference pelvis now, 0.1 .. 0.4 s ahead against the **measured** pelvis | required. The program takes the measured position, heading and orientation of the pelvis out of it. There is no "unknown": NaN raises `ValueError`. Without odometry use a tracker that needs no position, such as `baselines/cbwbt` |
| `obs.gyro` | [R, 3] | rad/s | pelvis | required |
| `obs.accel` | [R, 3] | m/s² | pelvis, at the IMU; +9.81 along z at rest upright | required; not used at the first call |
| `obs.quat` | [R, 4] | w x y z | pelvis in the world; its heading may drift | required |
| `obs.joint_pos`, `joint_vel` | [R, 29] | rad, rad/s | encoders, order of `robot.json` | required |
| `obs.issued` | [k, 29] | rad | all targets that were really sent, oldest first; only append | required: the filter finds the delay of the commands by it |
| `obs.step` | int | 20 ms | control step since `reset`, from 0 | required |
| `obs.ee`, `ee_hist` | [18], [5, 18] | m, - | palms minus reference palms, each in its own pelvis frame | part of the contract, but **v1.0 does not read them**: it works out the palms itself, from joint angles and the reference |
| `preview` | [n ≤ 51] frames | `motion.Reference` | the reference from now to 1 s ahead, 50 Hz; world linear, body-frame angular velocity of the base | fewer frames mean that the motion ends there; the last pose is carried on |

Call `reset(None, preview)` before the first step: the robot is taken to start near the first frame (about 5 cm, 0.2 rad, 0.5 m/s). The measured base may be 0 to 60 ms old, off by some centimetres, and corrected in
jumps ten times a second; `gtrack/odometry.py` has the errors that the program was developed with. A wrong shape or a number that is not finite raises `ValueError`; after an error inside a step, `reset`.

## Output: 29 position targets, rad

For joint drives with torque = `kp` (target - q) - `kd` q̇, cut at the limit. Order: left leg, right leg, waist (yaw, roll, pitch), left arm, right arm. **The targets belong to these gains** (`robots/unitree_g1/robot.json`); with
others the same targets mean other torques. They are often far from the joint angle on purpose: that difference is the torque.

| Joints, left and right | kp, Nm/rad | kd, Nms/rad | Limit, Nm | Top speed, rad/s |
|---|---:|---:|---:|---:|
| hip pitch, hip yaw, waist yaw | 40.18 | 2.56 | 88 | 35.52 |
| hip roll, knee | 99.1 | 6.31 | 139 | 22.7 |
| ankle pitch, ankle roll, waist roll, waist pitch | 28.5 | 1.81 | 50 | 37 |
| shoulder pitch, shoulder roll, shoulder yaw, elbow, wrist roll | 14.25 | 0.91 | 25 | 40.13 |
| wrist pitch, wrist yaw | 4.77 | 0.57 | 5 | 24.76 |

The simulated motors lose torque with speed (`limit_speed` in `cbwbt/plant.py`). `controller.planner.faults` counts steps in which planning failed and the drives held the estimated pose.

## Time

One core. About 2 to 3 ms per step on a laptop, up to 6 ms on a busy server. The work of a step is bounded by counts, so equal inputs give equal targets; only an emergency stop at about 15 ms looks at the clock. Send a target as
soon as it is there and hold it until the next one. The filter estimates a delay of up to about 50 ms by itself. If a step is skipped, pass the rows of both.

## A live reference

The program plans with what comes: it wants the full second. So a live source (a person, a planner, a policy) runs one second behind: keep a buffer of 51 frames at 50 Hz, append the newest, and give the buffer as preview. `clips.build_reference(qpos, model)`
computes velocities and body poses from root and joints. Frames may still change while they are ahead, but jumps in them are followed as if they were meant.

## Where to change something

`controller.py` checks the packet, rebuilds the measured base (`measured_pelvis`), closes small gaps under the reference (`settle`), runs the filter and then the planner, and describes the robot (`describe`).

| `estimator.c` | |
|---|---|
| `f` | one call: for every 5 ms row a step of MuJoCo with the commands that arrived, then corrections by gyro, encoders and accelerometer; chooses the delay |
| `locate`, `odometer` | position and heading from the measured base; its age and its jumps as a bank of small filters |
| `bear`, `carry` | load in the palms; drives: friction, stiffness, damping |

| `plan.c` | |
|---|---|
| `run` | one call, in this order: |
| `flatten`, `hasten`, `launch` | changes of the reference: flat soles, flips in the time that gravity gives |
| `replay` | the state at the moment when the new command will arrive |
| `footsteps` | where the coming steps land, and the path of the body above them |
| `support`, `low_support`, `bound` | weight on feet, hands and knees; postures near the floor; joint ranges |
| `advance` | one 20 ms stage of the plan: dynamics, contact, and their derivatives |
| `backward`, `cost`, `error` | the goals and their weights, and one backward sweep (iLQR) |

Weights are in `reference_gain` and `fast_gain`, factors on them in `refit`, rules in macros (`#ifndef NAME`), which a trial sets without an edit: `CBWBT_TRIAL="-DPALM_GAIN=900" python -m gtrack.bench controller --on example`.
Compare a change in pairs with `lab.py eval` ([method](method.md)).

## Before anybody thinks of hardware

This is a research program for simulation. **It has no safety layer and there is no deployment code here.** At least these are open:

- limits on torque, joint speed, tilt and time-out outside of this program, an emergency stop, a gantry, and nobody near the robot
- the gains above on the real drives, the order and signs of joints, IMU axes, and the delay of the whole chain
- a measured base at 50 Hz with errors not worse than in `gtrack/odometry.py`, and what to do when it fails: the program trusts it
- a check of every reference: the program trusts each frame, and one broken frame within its 1 s of preview can make it fall before that frame comes. `examples/track_my_motion.py` warns about jumps, `gtrack.convert.hold_end` holds the last good frame
- your motion in `hard` and `push`, many seeds, with your robot's mass, hands and friction in the model; no fall and no fault
- computing time on the robot's own computer, several times slower than a laptop
- standing first, then slow motions with small steps; no jumps, flips or floor work
