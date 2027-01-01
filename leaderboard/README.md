# On the motions of the public leaderboard

[README](../README.md) · [Results](../results/README.md)

Runs a program in the evaluator of the [Motion Tracking Leaderboard](https://haoyangweng.pages.dev/sim2real/leaderboard/)
([EGalahad/sim2real](https://github.com/EGalahad/sim2real), commit `cc36b5e`) and adds errors in the world frame. Nothing was submitted to the board.
The motions are evaluation data: **nothing from here may reach the learning sessions.**

## Set-up (Linux)

```bash
git clone https://github.com/EGalahad/sim2real third_party/sim2real
git -C third_party/sim2real checkout cc36b5e
cp leaderboard/heuristic_hero_s.py third_party/sim2real/sim2real/rl_policy/observations/
echo "from .heuristic_hero_s import *" >> third_party/sim2real/sim2real/rl_policy/observations/__init__.py
uv sync --frozen --extra inference-cpu --project third_party/sim2real
curl -L -o third_party/sim2real/g1-mode_13_15.xml https://huggingface.co/elijahgalahad/g1_xmls/resolve/main/g1-mode_13_15.xml
```

The motions (MotionDecode, under the terms of its authors) are fetched by the evaluator; run this once in `third_party/sim2real`:

```bash
.venv/bin/python scripts/tracking_experiment/run_motiondecode_eval.py --download --dry-run --policy x=x --output-dir /tmp/x --splits locomotion manipulation ground dance
```

## Run

```bash
leaderboard/run.sh controller my_program                     # all four sets
LIMIT=3 leaderboard/run.sh controller smoke locomotion       # the first three motions of one set
```

Results in `runs/leaderboard/NAME/out`: the evaluator's own `summary.json` per set and `world_metrics.json` with the errors in the world.

## Broken last frames

The official result is the one on the published files. This is a second measurement, made because of our own failures: many of them came in the last second of a motion.

**What is wrong.** In 104 of the 228 files the last frame (120 Hz) does not belong to the motion: the pelvis jumps by up to 15.1 m in 1/120 s. The CSV files of the original release have it too.
The evaluator knows of it and leaves that frame out of its error of the base, but not out of the preview that a tracker reads.

| Set | Files with such an end | Seen at the evaluator's 50 Hz | Jump of the pelvis: largest, median | Jumps elsewhere, left alone |
|---|---:|---:|---:|---:|
| Locomotion, 80 | 51 | 22 | 15.12 m, 0.85 m | 7 in 4 motions |
| Manipulation, 48 | 3 | 3 | 0.22 m, 0.12 m | 1 in 1 |
| Ground, 60 | 18 | 11 | 0.58 m, 0.15 m | 13 in 6 |
| Dance, 40 | 32 | 13 | 0.79 m, 0.26 m | 1,316 in 38 |

**The repair**, the same for every tracker: `repair_dataset.py` writes a copy in which the last good frame is held. Its rule was fixed before the files were scanned and is written at its top.

```bash
python leaderboard/repair_dataset.py third_party/sim2real/datasets/motiondecode third_party/motiondecode_repaired
DATASETS=third_party/motiondecode_repaired leaderboard/run.sh controller my_program_repaired
```

**What it changes.** Only the two programs that plan gain: ours fails 19 instead of 32 times, that of Xie, Wang, & Yue 25 instead of 35. HERO-S, heuristic-humanoid, MimicNow and SONIC fail
exactly as often as before. The 13 failures that disappear for us were all in the last 0.66 s of a motion. One of the ten of Xie, Wang, & Yue came 8 s before the end and is most likely chance: their planner depends on the computer's load.
In the 124 untouched files no failure changes for anybody. Since the repair favours us, it stands [beside the official numbers](../results/README.md#motions-of-the-public-leaderboard), not in their place.

## What to know when reading the numbers

- The board lists policies as ONNX files. Ours runs inside an observation term, and an identity ONNX passes its 29 targets on. The evaluator is otherwise unchanged.
- Our program reads the **exact position of the base**, as the evaluator gives it. Most entries of the board do not read it. It also reads encoders and IMU every 5 ms.
- "Now" is the reference frame of the same instant as the measured state (the evaluator's motion step minus one). A tracker that is exactly on time then lies 15 to
  20 ms behind the frame that is scored: 5 to 6 cm at 3 m/s.
- The planner works with a description of the board's robot (`make_robot.py`: masses, ranges, torque limits). Friction, sole outline and joint stops of that plant are not
  described to it; the filter finds the friction.
- World errors are means up to a failure. An entry that falls early looks better in them than it is, so read them with the number of failures.
