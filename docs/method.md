# The method

[README](../README.md) · [Protocol](../learning/PROTOCOL.md) · [Steps](../learning/steps/README.md) · [Record](../learning/record/README.md)

This is not the official code of the SIMON paper. It is a personal project that uses SIMON to make a heuristic tracker. The official code of SIMON will be released once the review at the authors' institution is complete.

One program, several coding agents, one judge. The agents read failed runs and change C code; nobody tunes weights by gradient. The way of working is that of
[SIMON](https://simon-agentic-humanoid.github.io/) ([paper](https://arxiv.org/abs/2612.35514)): sessions that share their experience and skills in language, with physics as the verifier. SIMON's sessions
write programs for motions, and a fixed tracker executes them. Here the tracker itself is the program that is written.

```mermaid
flowchart LR
  A["<b>Inspect</b><br/>failed runs of<br/>practice motions"] --> H["<b>Edit</b><br/>one hypothesis,<br/>own copy"]
  H --> C["<b>Compare</b><br/>in pairs with the<br/>present program"]
  C --> G{"<b>Gate</b><br/>validation and<br/>fresh motions"}
  G -- wins --> I[("<b>Present program</b>")]
  G -- refused --> L[("<b>Lessons, skills</b><br/>shared by all")]
  C --> L
  L --> A
  I -- merge --> H
```

## The parts

**Referee.** `gtrack/episode.py` runs the program on a motion in MuJoCo with everything that it does not know: friction, masses, payload, drive gains, delays, shoves, sensor noise, and the
error of the measured base. Every random number follows from the name of the motion and a seed, so two programs meet exactly the same difficulties. Its files are frozen by their sha256 at the start of a run, and the
gate refuses to work if one of them changed. The score (`loss` in `gtrack/bench.py`) is one number between 0 and 1 in which staying up counts most, then the place of palms and base **in the world**.

**Sessions.** Each has a folder with its own copy of the program, its own practice motions and a starting focus (standing, walking, estimator, palms, floor, shoves, jumps, constants). They work in rounds, see
[PROTOCOL.md](../learning/PROTOCOL.md). They may read everything except the test lists, and write only in their folder and through `lab.py`.

**Paired comparison.** `lab.py eval` runs the changed program and the incumbent on the same motions and draws and looks at the differences per motion. Motions differ far more from each other than two states of a
program do: a change of 0.005 is invisible in the means and clear in the pairs. The interval is a bootstrap over motions.

**Gate.** `lab.py promote` is the only way into the incumbent. It runs validation motions, which no session sees, and random motions that are drawn anew for every attempt, in four conditions (`train`, `hard`, `push` with strong shoves, `clean`; `gtrack/randomize.py`). The candidate
wins if the whole 95 % interval of the paired change lies below 0, it loses no more than 0.5 % of the runs net, and its computing time and planner faults stay within limits. Everything is recorded, refusals included. The first run has one exception, its last step: the gate was neutral, and the coordinator took the
final bundle in by a decision that is written down ([the steps](../learning/steps/README.md)).

**One incumbent, three-way merges.** All sessions improve the same program. If it moved on meanwhile, `lab.py rebase` merges the changes of both sides with `git merge-file`, and the session tests again. So gains of
different sessions add up within minutes, and no session works for hours on an old base.

**Lessons and skills.** Every finding goes to a file that all sessions read at the start of a round: what was tried, the mechanism, the numbers, also when it failed. Half of the value is in the closed doors.

## What we learned about running it

Numbers are from the first run on 31 December 2026: eight sessions, six and a half hours, one incumbent. The [table of the steps](../learning/steps/README.md), the [lessons](../learning/lessons.jsonl) and the [whole record](../learning/record/README.md) are here.

- **The size of the gate decides what you can learn.** With 780 runs the interval was +-0.016 wide, with 1,770 runs +-0.006, with 3,190 and later 3,920 runs +-0.004. The first steps gained 0.02 to 0.07 and passed any gate. Later gains were 0.003 to 0.01, and for an hour
  everything was refused although most means were negative. Start small, and enlarge the gate when the gains shrink.
- **Near misses add up.** Changes of 0.002 to 0.007 from seven sessions, several of them refused alone, were joined into one candidate (step 15), which passed with -0.016. One session did the merging and tested every part inside the bundle.
- **Random motions, not favourites.** Practice sets of 75 motions overestimated gains, up to threefold (E028). Since step 8 most motions of the gate are drawn at random from 129,514, and sessions tested on random draws too.
- **Motions chosen because they failed are biased.** On a list of failures of seed 0 every change that merely shuffles the runs "rescues" some (E063). Use other seeds on such lists.
- **Oracles before estimators.** Hand the hidden truth to the program and measure what it would bring. True position and heading brought nothing, true velocity 0.09 and true joint friction 0.05 of the loss in `hard`: only then was a filter
  for it worth writing (E001, E025, E037). `learning/tools/ablate.py` does the reverse, removing one disturbance at a time.
- **All constants at once.** Testing gains one at a time drowns in noise. A random design in mirrored pairs estimated the slopes of 48 constants together from 82 samples and gave step 13 (E050). `learning/tools/design.py`.
- **A better model is not better control.** A contact model that predicted one step 42 % better made the robot fall more (E029), and the same attempt of another session brought nothing (E031). Close the loop before you believe an improvement.
- **The program must not decide by the clock.** From step 15 to step 17 it skipped work when it was late. Equal runs were then no longer equal, and a loaded computer made the robot worse (E092, E102). Count work, not time. Rounding alone re-rolls a third of the
  critical runs on hard motions (E090), so small differences on hard sets mean nothing.
- **Judge computing time relative to the incumbent.** An absolute limit, measured while eight sessions shared the machine, refused a good step (the planning horizon, later step 4). The gate now compares both programs under the same load.
- **The score will be corrected on the way.** It counted errors in the pelvis frame at first. Since every comparison is paired, the score could change after step 4 without repeating anything. Losses before and after cannot be compared.
- **Look for plain errors first.** The largest single cause of planner failures was a write beyond a row of a matrix (step 1, E002). A second index error was found by a newer compiler at step 16. Run the sanitizers early.

What `lab.py` does better than the lab of the first run: that one had only two sets of random draws per incumbent, which alternated when candidates were refused, so a third attempt met the draws of the first.
Here every attempt gets new ones. The hashes of the referee are checked by the gate itself, and `bonesrand` leaves the test motions out.

## What is unseen

LAFAN1 subject 5 (`test_lafan`) and the cartwheels were kept away from the computers that simulated, and nobody practised on them. The same holds for the reach sets and the motions of the public leaderboard.

They were not measured only once, though. Besides the final program, step 16 ran on the test lists and on the leaderboard's motions, while the learning went on. The sessions were not told the results, but the coordinator,
who chose later topics, could see them. So these motions are new to the program, and the measurement is not blind in the strict sense.

For BONES-SEED this is **not** so. The test lists were drawn from it before the first run began, and were kept away for the first hour and a half. From step 8 on the sessions trained on all standard motions of BONES-SEED, as MimicNow and
heuristic-humanoid did, to compare at the same scale. The practice lists made from that sweep contain 24 of the 143 motions of `test_everyday`, `test_floor` and `test_cartwheel`, 12 of them in the lists of failures, and most of the others
have a sister take or another actor in them. 12 of the 90 validation motions of BONES-SEED are in the lists too. So results on BONES-SEED say how well the program covers the collection, not how it does on new motions. `gtrack/shards.py`
now leaves validation and test motions out.

## Cost

A run of ten seconds takes two to four seconds of one core, so an `eval` on 76 motions with two seeds is a matter of a minute on 8 cores. The full gate (7,840 runs for both programs) needs 5 to 7 core hours: a few minutes on 128 cores, half an hour on
12. Make it smaller in `learning/gate.json` while the gains are large.

## Another robot, another task

The referee is the contract. To change the task, change `loss` and the randomization before the run starts, and choose practice, validation and test motions by a rule and a seed (`python -m gtrack.prepare split`). The
simulator takes other robots through `robots/`, in the format of `cbwbt`, but this program has been changed with the G1 only, and the inputs in `gtrack/contract.py` name its wrists.
