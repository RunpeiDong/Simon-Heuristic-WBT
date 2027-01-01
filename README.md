<h1 align="center">SIMON as a Heuristic Global Whole-Body Motion Tracker</h1>

> [!IMPORTANT]
> **This is not the official code of the SIMON paper. It is a personal project that uses SIMON to make a heuristic tracker.**
>
> The official code of SIMON will be released once the review at the authors' institution is complete.

<p align="center">
  <a href="https://simon-heuristic-tracker.github.io"><img src="https://img.shields.io/badge/Project_page-b23a2a?style=for-the-badge&logo=html5&logoColor=f1ebdd" alt="Project page"></a>
  <a href="#use-the-tracker"><img src="https://img.shields.io/badge/Use_the_tracker-2a63b0?style=for-the-badge&logo=c&logoColor=f1ebdd" alt="Use the tracker"></a>
  <a href="#learn-a-tracker"><img src="https://img.shields.io/badge/Learn_a_tracker-2a63b0?style=for-the-badge&logo=gitbook&logoColor=f1ebdd" alt="Learn a tracker"></a>
  <a href="#results"><img src="https://img.shields.io/badge/Results-f1ebdd?style=for-the-badge" alt="Results"></a>
  <a href="learning/record/README.md"><img src="https://img.shields.io/badge/Record-f1ebdd?style=for-the-badge" alt="Record of the learning"></a>
</p>
<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/licence-MIT-6b6558?style=flat-square" alt="MIT licence"></a>
  <a href="pyproject.toml"><img src="https://img.shields.io/badge/Python-3.11+-6b6558?style=flat-square" alt="Python 3.11 or newer"></a>
  <a href="https://github.com/google-deepmind/mujoco"><img src="https://img.shields.io/badge/MuJoCo-3.11-6b6558?style=flat-square" alt="MuJoCo 3.11"></a>
  <a href="controller"><img src="https://img.shields.io/badge/neural_network-none-6b6558?style=flat-square" alt="No neural network"></a>
  <a href="robots/unitree_g1"><img src="https://img.shields.io/badge/robot-Unitree_G1-6b6558?style=flat-square" alt="Robot: Unitree G1"></a>
</p>

<img src="docs/media/opening.webp" alt="In simulation, a Unitree G1 runs up, does a side flip and lands, controlled by this program." width="100%">

<!-- numbers -->
<table align="center">
<tr>
<td align="center" width="33%"><b>98.8 %</b><br>of 129,514 motions finished<br><sub>practice data, hidden disturbances</sub></td>
<td align="center" width="33%"><b>3.5 cm</b><br>base error in the world<br><sub>the same runs, mean of the finished</sub></td>
<td align="center" width="33%"><b>3.5 cm</b><br>palm error in the world<br><sub>the same runs, mean of the finished</sub></td>
</tr>
<tr>
<td align="center" width="33%"><b>512 of 512</b><br>reaches within 3 cm<br><sub>held out, exact base; 508 with odometry errors</sub></td>
<td align="center" width="33%"><b>40 of 58</b><br>flips without a fall<br><sub>practice data, nominal robot; 132 of 232 disturbed</sub></td>
<td align="center" width="33%"><b>2.5 ms</b><br>per step, of 20 ms<br><sub>one laptop core, median; slowest 16.0 ms</sub></td>
</tr>
</table>
<p align="center"><sub>All in simulation.</sub></p>
<!-- /numbers -->

**SIMON (Heuristic HERO-S) v1.0** is a tracker for the Unitree G1: a program of about 160 KB of C and Python that makes the robot follow a motion at its place in the world. At run time it also needs the MuJoCo library (about 10 MB) for the robot's kinematics and dynamics. Coding agents developed it
from the [open-source program of Xie, Wang, & Yue](https://fxxie2.github.io/cbwbt_blog/), working as
[SIMON](https://simon-agentic-humanoid.github.io/) does ([paper](https://arxiv.org/abs/2612.35514)): sessions that share experience and skills, with physics as the judge. SIMON's sessions write programs for motions, which
a learned tracker, HERO-S, executes. Here they work on the tracker itself.

## What is global tracking?

A local tracker follows the reference relative to its own pelvis, so errors in where the robot is add up as drift. A global tracker is also told where its base and palms are against the reference, from odometry, so it corrects the drift.

<img src="docs/media/drift.gif" alt="Two G1 robots do the same two squats and a turn beside a translucent red reference. The left one stays near it, the right one drifts away." width="100%">

<sub>The same hidden disturbances. Left: this program. Right: the program it started from, which has no input for its position. Red: the reference.</sub>

## Use the tracker

```bash
python examples/minimal_loop.py                                   # the whole loop in plain MuJoCo
python examples/track_my_motion.py MY_MOTION.csv --out mine.mp4   # your motion of a G1: warnings, errors, film
python -m gtrack.play controller example --out runs/example.png   # a run with hidden disturbances
```

[Install](#install) it first. The **[tracker guide](docs/tracker.md)** says what goes in, what comes out, and where to change something.

## Learn a tracker

Coding agents can go on improving this program, or write another one. A referee takes only what is better.

- [The method](docs/method.md), and what we learned about running it
- [The protocol](learning/PROTOCOL.md) that every session reads, and [the prompt](learning/session_prompt.md) that starts it
- [Repeat the learning](#repeat-the-learning), on one computer

## How it works

```mermaid
flowchart LR
  S["<b>Sensors</b><br/>encoders and IMU"] --> E
  B["<b>Measured base</b><br/>odometry"] --> E
  R["<b>Reference</b><br/>one second ahead"] --> G
  E["<b>Estimate</b><br/>motion, friction,<br/>load, delay"] --> G["<b>Goals</b><br/>footsteps,<br/>balance, place"]
  G --> P["<b>Plan</b><br/>iLQR, half a second<br/>through contact"]
  E --> P
  P --> T["<b>Send</b><br/>29 joint targets<br/>every 20 ms"]
```

Where the robot is off comes as two differences to the reference, one of the base and one of the palms. HERO-S reads both differences. Ours reads the one of the base and works out the one of the palms itself, from joint angles and the reference.

It started from [the program of Fengze Xie, Yuyang Wang, Yisong Yue](https://fxxie2.github.io/cbwbt_blog/), called Xie, Wang, & Yue on this page. Eight sessions improved it in six and a half hours. The [intermediate programs of the learning](learning/steps/README.md), the
[lessons](learning/lessons.jsonl) and the [record of every session](learning/record/README.md) are here.

## Results

<!-- results -->
Every fourth of the 129,514 standard motions of BONES-SEED with all hidden disturbances, one run each; only a fall ends a run. Means over the runs without a fall, in the world, in cm and degrees.

| Tracker | Reads position | No fall % | Base | Palms | 14 bodies | Heading | Joints |
|---|---|---:|---:|---:|---:|---:|---:|
| SIMON (Heuristic HERO-S) | yes | 98.9 | **3.5** | **3.5** | **4.6** | **1.9** | **1.8** |
| HERO-S | yes | 89.4 | 7.3 | 8.0 | 8.7 | 3.8 | – |
| Xie, Wang, & Yue | no | 95.4 | 21.0 | 22.4 | 21.3 | 6.3 | 2.6 |
| heuristic-humanoid (Zichong's) | no | 52.5 | 49.3 | 50.6 | 50.5 | 16.5 | 4.6 |
| SONIC v1.0 | no | 93.4 | 24.7 | 25.8 | 25.4 | 6.9 | 6.0 |
| MimicNow | no | **99.1** | 23.0 | 24.6 | 23.9 | 2.6 | 4.0 |
<!-- /results -->

Best in bold. A tracker that does not read its position cannot hold a place in the world: the table shows what that input is worth, not who has the better posture. [All tables](results/README.md)

**HERO-S: results only. Its weights are not released yet; the release is still under review at the authors' institution.**

**What is unseen.** LAFAN1 subject 5, the reaches and the motions of the public leaderboard were never practised on. BONES-SEED is practice data, as for MimicNow and heuristic-humanoid: 24 of the 143 motions of its test lists were even in the
sessions' practice lists. [Details](docs/method.md#what-is-unseen)

### Pushed

<!-- pushes -->
One push on the torso, 800 runs per strength on 50 test motions, with hidden disturbances. In percent of all runs, 3 s after a push of 40 N·s (400 N for 0.1 s); in place: within 10 cm of the reference in the world. In brackets 95 % intervals.

| Tracker | Reads position | Up and in place % | Still up % | Half of the runs fall at, N·s |
|---|---|---|---|---|
| SIMON (Heuristic HERO-S) | yes | **76 [69, 82]** | 76 [70, 82] | 54 [51, 58] |
| HERO-S | yes | 22 [16, 29] | 37 [29, 46] | 34 [29, 38] |
| Xie, Wang, & Yue | no | 10 [4, 16] | 56 [49, 63] | 44 [39, 48] |
| heuristic-humanoid (Zichong's) | no | 3 [0, 8] | 19 [12, 28] | 0 [0, 13] |
| SONIC v1.0 | no | 3 [0, 8] | 60 [52, 68] | 46 [41, 52] |
| MimicNow | no | 6 [2, 12] | **84 [78, 90]** | **65 [59, 70]** |

**MimicNow is the hardest to push over**; ours comes back to its place most often. A tracker that does not read its position cannot know that it was moved: without any push those four are in place in only 6 to 27 % of the runs.
<!-- /pushes -->

**Not the same practice.** HERO-S was not trained on shoves of this strength. Our agents practised shoves of 20 to 70 N·s in the last two hours of the learning, so this comparison favours ours. Before that practice, an interim program reached 56 % against 21 % for HERO-S in the same test on other motions.

<details>
<summary>Where the tests come from</summary>

| Test | Source |
|---|---|
| Held-out benchmark: Locomotion 80, Manipulation 48, Ground 60, Dance 40 | [Motion Tracking Leaderboard](https://haoyangweng.pages.dev/sim2real/leaderboard/) of [sim2real](https://github.com/EGalahad/sim2real), motions chosen by its authors from [MotionDecode](https://huggingface.co/datasets/CMRobot/MotionDecode), from ChingMu |
| Pushes | our own test: 50 motions of the test lists, 29 of BONES-SEED and 21 of LAFAN1 subject 5; its script is not part of this repository |
| EE Reach 512, Low Reach 192 | [SIMON](https://arxiv.org/abs/2612.35514); run with the benchmark of the HERO-S package, which is not part of this repository |
| Benchmark of Xie, Wang, & Yue | [cbwbt_blog](https://github.com/fxxie2/cbwbt_blog), on LAFAN1 and BONES-SEED |
| All kinds of motion | [BONES-SEED](https://huggingface.co/datasets/bones-studio/seed) |

[How to get and run the other trackers](docs/trackers.md)
</details>

## Install

Linux with `gcc`, or macOS with the command line tools of Xcode. Python 3.11 or newer.

```bash
git clone https://github.com/RunpeiDong/Simon-Heuristic-WBT.git
cd Simon-Heuristic-WBT
python3 -m venv .venv
source .venv/bin/activate
pip install -e '.[test]'
python -m pytest
```

The tests take about a minute and need no dataset. The C code is compiled at the first use.

<details>
<summary>More to look at</summary>

```bash
python -m gtrack.play controller example --out runs/example.mp4       # a film (needs ffmpeg)
python -m gtrack.play baselines/cbwbt example --out runs/cbwbt.png    # the program it started from, same draws
```

Without `--out` a window opens (on macOS with `mjpython` in place of `python`). `example` is a motion written by a formula.
</details>

## Evaluate

[Prepare the motions](data/README.md) first; they are not included. Without them, `--on example` works.

```bash
# the referee: base and palms in the world, under hidden disturbances
python -m gtrack.bench controller --on valid_lafan --seeds 0-1 --conditions train,hard --out runs/valid.json
# the benchmark of Xie, Wang, & Yue, for any tracker
python -m gtrack.cbwbt_bench program:controller --on valid_lafan --out runs/cbwbt.json
# every 20th of the standard motions of BONES-SEED
python -m gtrack.sweep program:controller --out runs/sweep.npy --share 20
```

<details>
<summary>The four conditions of the referee</summary>

| | |
|---|---|
| `train` | hidden friction, masses, payload up to 1.5 kg in each palm, drive gains, delay, a shove every 4 to 6 s, sensor noise, odometry errors, a start off the reference |
| `hard` | also late and lost commands, weak motors with dry friction, a tilted IMU, a sloping floor, a worse measured base |
| `push` | as `train` with strong shoves: 20 to 70 N·s on the trunk or the pelvis within 0.1 to 0.2 s, from any side; the robot may be moved by up to 1.2 m and has to come back |
| `clean` | nominal robot, exact sensors |
</details>

Also here: the [public leaderboard](leaderboard/README.md) and [path-traced films](docs/trackers.md#surfaces-of-the-g1-for-films).

## Repeat the learning

One computer is enough; more cores make it faster. `lab.py` compares every change with the present best program on the same motions and draws, and a candidate replaces it only if it wins at the gate. Open one terminal per session, `s1` to `s8`.

```bash
python lab.py init --start learning/steps/step_000   # or --start controller
python lab.py new s1                                 # a copy of the program for session s1
claude "$(python lab.py prompt s1)"                  # or another coding agent
python lab.py status
```

<details>
<summary>The whole cycle by hand in two minutes, without an agent and without data</summary>

```bash
export LAB_DIR=runs/demo
python lab.py init --start baselines/cbwbt --gate learning/gate_example.json
python lab.py new s1
cp controller/controller.py controller/plan.c controller/estimator.c controller/robot.h runs/demo/sessions/s1/work/
python lab.py eval runs/demo/sessions/s1/work --on example
python lab.py promote runs/demo/sessions/s1/work --session s1 --note "the finished program"
```
</details>

`LAB_HOST=user@computer` moves the simulations to another machine over ssh. [More in learning/](learning/README.md)

## Limits

- **Nothing has run on a real robot yet.** All results are from simulation, and the program plans with the model that is simulated, apart from the randomization.
- It needs a measured base, position and heading. The odometry errors here are a model.
- It knows one robot, the G1 with 29 joints.
- **One motor differs for two of the compared networks.** The simulated G1 has the 88 N·m hip pitch motor; HERO-S and SONIC v1.0 were made for the version with 139 N·m. [Measured again with that motor](docs/trackers.md#the-hip-motor), no rank changes.
- Hardest: strong shoves, high jumps with turns, sprints from standing, and floors with friction below 0.4.
- Runs repeat bit by bit, unless a step takes more than about 15 ms and an emergency stop ends the planning.
- **It trusts every frame of the reference.** One broken frame within its 1 s of preview can make it fall, and a motion that floats above the floor is followed in the air. Check references first: `examples/track_my_motion.py` warns about jumps, and `--hold-end` repeats the last good frame.

What could come next: strong shoves, of which many still end in a fall; flips, above all from standing; sprints and fast turns, where friction decides; long, lively dances.

<details>
<summary>What is in which folder</summary>

| Path | Content |
|---|---|
| `controller/` | the program, v1.0: `plan.c` (planner, footsteps, rules), `estimator.c` (filter), `controller.py` (inputs), `robot.h` |
| `examples/` | the minimal loop, and the way from your motion to a film |
| `gtrack/` | the referee: inputs, odometry, randomization, one run, benches, viewer, data preparation, adapters |
| `cbwbt/`, `robots/` | simulator of Xie, Wang, & Yue and the model of the G1 |
| `lab.py`, `learning/` | the learning: protocol, prompts, gate, lessons, skills, tools, intermediate programs, record |
| `baselines/cbwbt/` | the program it started from |
| `results/` | result files and the tables made from them |
| `sets/` | names of the motions: practice, validation, test. **Learning must never use `test_*`** |
| `leaderboard/`, `film/` | the public leaderboard's evaluator, path-traced films |
| `tests/` | run without any dataset |
</details>

## Citation

This is a personal project and has no paper of its own. If you need a citation, please consider citing SIMON:

```bibtex
@article{dong2026simon,
  title   = {Do as SIMON Says: Agentic Self-Improving Motion Synthesis for Humanoid Robots},
  author  = {Dong, Runpei and He, Xialin and Gupta, Saurabh and Liu, C. Karen},
  journal = {arXiv preprint arXiv:2612.35514},
  year    = {2026}
}
```

## Credits

- **The program it started from**, its simulator, its benchmark and the robot model: [cbwbt_blog](https://github.com/fxxie2/cbwbt_blog) by Fengze Xie, Yuyang Wang, Yisong Yue, MIT licence.
- **The way of learning:** [SIMON](https://simon-agentic-humanoid.github.io/).
- **The held-out benchmark:** [sim2real](https://github.com/EGalahad/sim2real) by the RoboParty Lab Team, on motions of [MotionDecode](https://huggingface.co/datasets/CMRobot/MotionDecode), from ChingMu.
- **Motion data:** [BONES-SEED](https://huggingface.co/datasets/bones-studio/seed) by [Bones Studio](https://bones.studio/); [LAFAN1](https://github.com/ubisoft/ubisoft-laforge-animation-dataset) by Ubisoft La Forge, for the G1 from the
  [LAFAN1 Retargeting Dataset](https://huggingface.co/datasets/lvhaidong/LAFAN1_Retargeting_Dataset).
- **The other trackers:** [heuristic-humanoid](https://github.com/cr8br0ze/heuristic-humanoid) by Zichong Meng, MIT licence; [MimicNow](https://github.com/wangyenjen/MimicNow) by Yen-Jen Wang and co-authors, Apache-2.0;
  [SONIC](https://huggingface.co/nvidia/GEAR-SONIC) by NVIDIA, under its own licence.
- **The robot:** the [Unitree G1](https://github.com/unitreerobotics/unitree_ros), BSD 3-Clause.

## Licence

Code: [MIT](LICENSE). The simulator, the starting program and the robot model keep their authors' licences, and motion data has its owners' terms: [third-party notices](THIRD_PARTY_NOTICES.md).
