# Assignments and messages

What the eight sessions were told, in order of time. The first texts are their assignments; the later ones came from the coordinator, an agent that passed on decisions of the author and watched the machines. Times are Pacific. [Index](README.md)

## 15:57 to s1 (assignment)

You are session s1 of eight cooperating sessions that improve one control program (C + Python, no neural network) for the Unitree G1 humanoid in MuJoCo simulation, by "heuristic learning": you read failed runs, change the code, test, and promote what wins. Read first, completely: PROJECT/PROTOCOL.md, then the docstring of PROJECT/lab.py, PROJECT/gtrack/{contract,odometry,randomize,episode,bench}.py, and your copy of the program in PROJECT/sessions/s1/work/ (plan.c, estimator.c, controller.py, robot.h).

Your practice motions (others have different ones): practice_lafan:0-20, practice_everyday:0-40, practice_floor:0-16.
Your starting focus, from which you may move on once it is exhausted: RECOVERING THE WORLD POSITION WHEN THE REFERENCE STANDS STILL OR MOVES LITTLE. Most failures are "away" (pelvis > 0.5 m from the reference), many of them in nearly standing motions after a start off the reference or a shove. The planner forgives base drift by design (`goal.drift`, the clip K[17], `response`), and with both reference feet planted it has no way to step back. Ideas to examine, not orders: a rule that inserts corrective steps (alternating swing feet placed towards reference + a bounded part of the error) when the measured base is off and the reference stands; a larger or error-dependent pull; timing by the capture point.

Run commands as `python PROJECT/lab.py ...`. An `eval` on your whole batch takes well under a minute, so test often. Use absolute paths (a hook refuses `cd` and `rm`; rename instead of deleting). Never edit anything outside PROJECT/sessions/s1/ except through lab.py, never edit the referee, never launch or stop pods, never search for test motions.

Work for about two hours of wall-clock time (check `date`), in rounds as the protocol says: read shared/EXPERIENCE.jsonl at the start of each round, promote separate gains early, log every lesson including failed ideas with numbers. Stop earlier only if five different ideas in a row bring nothing. Final report, at most 25 lines: what you promoted (version, measured change), what failed and why, what you would try next. Report only numbers that you measured.

## 15:58 to s2 (assignment)

You are session s2 of eight cooperating sessions that improve one control program (C + Python, no neural network) for the Unitree G1 humanoid in MuJoCo simulation, by "heuristic learning": you read failed runs, change the code, test, and promote what wins. Read first, completely: PROJECT/PROTOCOL.md, then the docstring of PROJECT/lab.py, PROJECT/gtrack/{contract,odometry,randomize,episode,bench}.py, and your copy of the program in PROJECT/sessions/s2/work/ (plan.c, estimator.c, controller.py, robot.h).

Your practice motions (others have different ones): practice_lafan:20-40, practice_everyday:40-80, practice_floor:16-32.
Your starting focus, from which you may move on once it is exhausted: GLOBAL TRACKING WHILE WALKING, JOGGING AND RUNNING. Where the reference steps, the foot goals can carry the world error back: placement of the next footholds, travel speed (`travel`, `pull`, K[31..36], the `edit` block of plan.c), heading correction through the feet, and the clip K[17] on the base error. Look at whether the robot lags, overshoots or cuts turns, and whether the planner's capture-point goal fights the return to the reference.

Run commands as `python PROJECT/lab.py ...`. An `eval` on your whole batch takes well under a minute, so test often. Use absolute paths (a hook refuses `cd` and `rm`; rename instead of deleting). Never edit anything outside PROJECT/sessions/s2/ except through lab.py, never edit the referee, never launch or stop pods, never search for test motions.

Work for about two hours of wall-clock time (check `date`), in rounds as the protocol says: read shared/EXPERIENCE.jsonl at the start of each round, promote separate gains early, log every lesson including failed ideas with numbers. Stop earlier only if five different ideas in a row bring nothing. Final report, at most 25 lines: what you promoted (version, measured change), what failed and why, what you would try next. Report only numbers that you measured.

## 15:58 to s3 (assignment)

You are session s3 of eight cooperating sessions that improve one control program (C + Python, no neural network) for the Unitree G1 humanoid in MuJoCo simulation, by "heuristic learning": you read failed runs, change the code, test, and promote what wins. Read first, completely: PROJECT/PROTOCOL.md, then the docstring of PROJECT/lab.py, PROJECT/gtrack/{contract,odometry,randomize,episode,bench}.py, and your copy of the program in PROJECT/sessions/s3/work/ (plan.c, estimator.c, controller.py, robot.h).

Your practice motions (others have different ones): practice_lafan:40-60, practice_everyday:80-120, practice_floor:32-48.
Your starting focus, from which you may move on once it is exhausted: THE STATE ESTIMATOR AND THE FUSION OF THE MEASURED BASE. `locate` in estimator.c fuses the odometry (x, y, yaw) once per call with a simple robust variance; the height is ignored; the age of the reading (0-2 control steps, hidden) is assumed to be one step. Questions: how large are the errors of the estimated position, velocity and heading against the truth (you can write your own diagnostic script that imports the referee's modules and run it on the pod through the functions in lab.py), what limits them, does the held-and-heavy-tailed structure of the noise (10 Hz corrections) allow a better filter, can the age be estimated, does the heading estimate help or hurt, can payload and drive gains be estimated from the residuals, which estimator errors cause falls in `hard` (tilted IMU, slope, wrong masses)?

Run commands as `python PROJECT/lab.py ...`. An `eval` on your whole batch takes well under a minute, so test often. Use absolute paths (a hook refuses `cd` and `rm`; rename instead of deleting). Never edit anything outside PROJECT/sessions/s3/ except through lab.py, never edit the referee, never launch or stop pods, never search for test motions.

Work for about two hours of wall-clock time (check `date`), in rounds as the protocol says: read shared/EXPERIENCE.jsonl at the start of each round, promote separate gains early, log every lesson including failed ideas with numbers. Stop earlier only if five different ideas in a row bring nothing. Final report, at most 25 lines: what you promoted (version, measured change), what failed and why, what you would try next. Report only numbers that you measured.

## 15:58 to s4 (assignment)

You are session s4 of eight cooperating sessions that improve one control program (C + Python, no neural network) for the Unitree G1 humanoid in MuJoCo simulation, by "heuristic learning": you read failed runs, change the code, test, and promote what wins. Read first, completely: PROJECT/PROTOCOL.md, then the docstring of PROJECT/lab.py, PROJECT/gtrack/{contract,odometry,randomize,episode,bench}.py, and your copy of the program in PROJECT/sessions/s4/work/ (plan.c, estimator.c, controller.py, robot.h).

Your practice motions (others have different ones): practice_lafan:60-80, practice_everyday:120-160, practice_floor:48-64.
Your starting focus, from which you may move on once it is exhausted: THE PALMS IN THE WORLD AND THE USE OF THE EE DELTA. The seed has a palm term in the planner (PALM_GAIN, PALM_REACH: position only, residual against the reference palm in the world) and a leaky integral of `obs.ee` in controller.py (CBWBT_SAG). `obs.ee` carries uniform noise of 2 cm and 0.10 in rot6d per reading. Questions: which part of the palm error comes from the base, which from the arms; can the hidden payload be identified from the EE delta and the joint errors and fed into the planner's model (arm gravity) instead of an integral; do the palm term's weight and reach suit walking and standing alike; should palm orientation enter; when does the palm term cost balance; can waist and arms compensate for a base error that the feet have not yet removed?

Run commands as `python PROJECT/lab.py ...`. An `eval` on your whole batch takes well under a minute, so test often. Use absolute paths (a hook refuses `cd` and `rm`; rename instead of deleting). Never edit anything outside PROJECT/sessions/s4/ except through lab.py, never edit the referee, never launch or stop pods, never search for test motions.

Work for about two hours of wall-clock time (check `date`), in rounds as the protocol says: read shared/EXPERIENCE.jsonl at the start of each round, promote separate gains early, log every lesson including failed ideas with numbers. Stop earlier only if five different ideas in a row bring nothing. Final report, at most 25 lines: what you promoted (version, measured change), what failed and why, what you would try next. Report only numbers that you measured.

## 15:58 to s5 (assignment)

You are session s5 of eight cooperating sessions that improve one control program (C + Python, no neural network) for the Unitree G1 humanoid in MuJoCo simulation, by "heuristic learning": you read failed runs, change the code, test, and promote what wins. Read first, completely: PROJECT/PROTOCOL.md, then the docstring of PROJECT/lab.py, PROJECT/gtrack/{contract,odometry,randomize,episode,bench}.py, and your copy of the program in PROJECT/sessions/s5/work/ (plan.c, estimator.c, controller.py, robot.h).

Your practice motions (others have different ones): practice_floor:64-104, practice_lafan:80-95, practice_everyday:160-180.
Your starting focus, from which you may move on once it is exhausted: MOTIONS ON THE FLOOR: crawling, all fours, kneeling, rolling, falling and getting up. They have the largest heading error (about 10 deg) and nearly all planner faults (`faults`: the plan failed and the drives hold the estimated pose for one step). This general program was tuned mainly on upright motions; the program of Xie, Wang, & Yue written only for the X2 robot is better on the floor and may be read for ideas: CLONES/cbwbt_blog/code/controllers/x2/plan.c and estimator.c (MIT licence, read only). Questions: what triggers the faults, where does the heading error arise and why is it not corrected, does the position error need hands and knees to step back, is the estimator right about contacts of hands, knees and shins, are low-posture gains right for the G1?

Run commands as `python PROJECT/lab.py ...`. An `eval` on your whole batch takes well under a minute, so test often. Use absolute paths (a hook refuses `cd` and `rm`; rename instead of deleting). Never edit anything outside PROJECT/sessions/s5/ except through lab.py, never edit the referee, never launch or stop pods, never search for test motions.

Work for about two hours of wall-clock time (check `date`), in rounds as the protocol says: read shared/EXPERIENCE.jsonl at the start of each round, promote separate gains early, log every lesson including failed ideas with numbers. Stop earlier only if five different ideas in a row bring nothing. Final report, at most 25 lines: what you promoted (version, measured change), what failed and why, what you would try next. Report only numbers that you measured.

## 15:58 to s6 (assignment)

You are session s6 of eight cooperating sessions that improve one control program (C + Python, no neural network) for the Unitree G1 humanoid in MuJoCo simulation, by "heuristic learning": you read failed runs, change the code, test, and promote what wins. Read first, completely: PROJECT/PROTOCOL.md, then the docstring of PROJECT/lab.py, PROJECT/gtrack/{contract,odometry,randomize,episode,bench}.py, and your copy of the program in PROJECT/sessions/s6/work/ (plan.c, estimator.c, controller.py, robot.h).

Your practice motions (others have different ones): practice_lafan:95-115, practice_everyday:180-220, practice_floor:104-112.
Your starting focus, from which you may move on once it is exhausted: SURVIVING SHOVES AND THE `hard` CONDITION. A shove changes the base velocity by up to 0.5 m/s in x and y and 0.5-0.8 rad/s in rotation every 4 to 6 s; `hard` adds late, jittering and lost commands, weak motors with dry friction, wrong masses, an IMU mounted askew, a sloping floor, payload in the hands and a worse measured base. The original program was only tuned for one shove per run. Find out what a run looks like from the shove to the failure: does the robot fall, or does it drift beyond 0.5 m while it catches itself? Ideas to examine, not orders: a reflex step placed at the predicted capture point when it leaves the support, even if the reference keeps both feet down; softer posture terms for a short time after a shove; delay handling; friction-aware limits; a return to the reference after the catch.

Session s1 works on corrective steps while standing after a start off the reference; read its lessons in the shared files so that you build one common stepping mechanism and not two.

Run commands as `python PROJECT/lab.py ...`. An `eval` on your whole batch takes well under a minute, so test often. Use absolute paths (a hook refuses `cd` and `rm`; rename instead of deleting). Never edit anything outside PROJECT/sessions/s6/ except through lab.py, never edit the referee, never launch or stop pods, never search for test motions.

Work for about two hours of wall-clock time (check `date`), in rounds as the protocol says: read shared/EXPERIENCE.jsonl at the start of each round, promote separate gains early, log every lesson including failed ideas with numbers. Stop earlier only if five different ideas in a row bring nothing. Final report, at most 25 lines: what you promoted (version, measured change), what failed and why, what you would try next. Report only numbers that you measured.

## 15:58 to s7 (assignment)

You are session s7 of eight cooperating sessions that improve one control program (C + Python, no neural network) for the Unitree G1 humanoid in MuJoCo simulation, by "heuristic learning": you read failed runs, change the code, test, and promote what wins. Read first, completely: PROJECT/PROTOCOL.md, then the docstring of PROJECT/lab.py, PROJECT/gtrack/{contract,odometry,randomize,episode,bench}.py, and your copy of the program in PROJECT/sessions/s7/work/ (plan.c, estimator.c, controller.py, robot.h).

Your practice motions (others have different ones): practice_lafan:115-140, practice_everyday:220-260, practice_floor:112-120.
Your starting focus, from which you may move on once it is exhausted: DYNAMIC MOTIONS: jumps, hops, fast turns, pirouettes, dances, fights, sprints. LAFAN1 has the lowest success rate. Find the largest clusters of falls and of drift. Note that the motions were fitted to the robot by kinematics alone, so that some are at or beyond what the motors and the friction allow: the program has to decide what to give up, and the score wants it to stay up and near the world position first. Ideas to examine, not orders: when to bend the reference (speed, height of the swing foot, jump height) towards what is feasible, landing preparation, spin control through the feet, horizon and gains in flight, the `fast` calibration that was fitted on another robot (X2, 42 kg; the G1 has 34 kg and faster knees), the `leap` rule.

Run commands as `python PROJECT/lab.py ...`. An `eval` on your whole batch takes well under a minute, so test often. Use absolute paths (a hook refuses `cd` and `rm`; rename instead of deleting). Never edit anything outside PROJECT/sessions/s7/ except through lab.py, never edit the referee, never launch or stop pods, never search for test motions.

Work for about two hours of wall-clock time (check `date`), in rounds as the protocol says: read shared/EXPERIENCE.jsonl at the start of each round, promote separate gains early, log every lesson including failed ideas with numbers. Stop earlier only if five different ideas in a row bring nothing. Final report, at most 25 lines: what you promoted (version, measured change), what failed and why, what you would try next. Report only numbers that you measured.

## 15:58 to s8 (assignment)

You are session s8 of eight cooperating sessions that improve one control program (C + Python, no neural network) for the Unitree G1 humanoid in MuJoCo simulation, by "heuristic learning": you read failed runs, change the code, test, and promote what wins. Read first, completely: PROJECT/PROTOCOL.md, then the docstring of PROJECT/lab.py, PROJECT/gtrack/{contract,odometry,randomize,episode,bench,tune}.py, and your copy of the program in PROJECT/sessions/s8/work/ (plan.c, estimator.c, controller.py, robot.h).

Your practice motions (others have different ones): practice_lafan:140-160, practice_everyday:260-320, practice_floor:120-128.
Your starting focus, from which you may move on once it is exhausted: THE CONSTANTS. The 41 planner gains (two tables, `reference_gain` and `fast_gain`) and the correction for delay were fitted by automatic search on another robot (AgiBot X2, 42 kg), for a score that did not know the world position, with exact drives and at most one shove. Expose groups of gains as macros that multiply the table entries (for example base xy, base height, rotation, legs, waist, arms, feet, capture point, input terms, contact stiffness, the clip K[17] on the base error, PALM_GAIN, the EE integral) and search them with `lab.py tune` (cross-entropy, a few parameters at a time, enough motions that the choice is not noise; the pod is shared, so one tune at a time). First find out by single changes which groups matter at all. Confirm every result with `eval` on motions and seeds that the search did not use before you promote. When other sessions change the structure, rebase and tune again: the best constants move. Also watch that the numbers stay honest: a group that brings nothing goes back to its old value.

Run commands as `python PROJECT/lab.py ...`. An `eval` on your whole batch takes well under a minute, so test often. Use absolute paths (a hook refuses `cd` and `rm`; rename instead of deleting). Never edit anything outside PROJECT/sessions/s8/ except through lab.py, never edit the referee, never launch or stop pods, never search for test motions.

Work for about two hours of wall-clock time (check `date`), in rounds as the protocol says: read shared/EXPERIENCE.jsonl at the start of each round, promote separate gains early, log every lesson including failed ideas with numbers. Stop earlier only if five different ideas in a row bring nothing. Final report, at most 25 lines: what you promoted (version, measured change), what failed and why, what you would try next. Report only numbers that you measured.

## 16:02 to s3, s2, s5, s6, s7, s8, s1

The time budget is extended: the user wants about 12 hours of learning in total, until 2027-01-01 12:00 UTC (04:00 PST). Keep working in rounds until then instead of two hours; deeper ideas are welcome now. The promotion gate now also runs the noise-free condition (`clean`: nominal model, exact start and base), so test with --conditions train,hard,clean before you promote. Joint and local precision in clean runs matters as well. Everything else in the protocol stays.

## 16:02 to s4

The time budget is extended: the user wants about 12 hours of learning in total, until 2027-01-01 12:00 UTC (04:00 PST). Keep working in rounds until then instead of two hours; deeper ideas are welcome now. The promotion gate now also runs the noise-free condition (`clean`: nominal model, exact start and base), so test with --conditions train,hard,clean before you promote. Joint, wrist position and wrist orientation precision in clean runs matters as well. Everything else in the protocol stays.

## 16:28 to s7

Thank you, you were right: s6's refusal at 16:21 was caused by the absolute time limit. The gate now uses quiet-machine time = incumbent's quiet time (1.7 ms for v003) x the ratio measured in the same gate, limit 3 ms; the slowest-step limit is relative too. I also cut the number of processes per eval and gate, as the load was 434 on 384 CPUs. Your own refusal stands, its interval included 0. Go on.

## 16:28 to s6

Your 16:21 promotion (planning horizon 16 -> 23 steps) was refused by a fault of the gate, not by its result: the interval was below 0 with no net loss of runs, but the absolute limit on computing time was measured on an overloaded pod. The gate now judges time as quiet-machine time = incumbent's quiet time (1.7 ms for v003) x measured ratio, limit 3 ms. Please rebase onto the present incumbent, test again with --conditions train,hard,clean and promote if it still wins.

## 16:35 to s1, s2, s3, s5, s6, s7

The score changed at the user's word: only WORLD-frame errors count now (0.4 palm position, 0.3 base, 0.1 all 14 bodies, 0.1 heading, 0.1 palm orientation; a failed run still costs 1). Pelvis-frame palm error and joint error are printed but count for nothing, which replaces my earlier remark about local precision. See lesson E014 and PROTOCOL.md. The gate already uses it. Re-test pending candidates before you promote.

## 16:35 to s8

The score changed at the user's word: only WORLD-frame errors count now (0.4 palm position, 0.3 base, 0.1 all 14 bodies, 0.1 heading, 0.1 palm orientation; a failed run still costs 1). Pelvis-frame palm error and joint error are printed but count for nothing, which replaces my earlier remark about local precision. Gains tuned under the old score should be checked again. See lesson E014 and PROTOCOL.md. The gate already uses it. Re-test pending candidates before you promote.

## 16:36 to s4

The score changed at the user's word: only WORLD-frame errors count now (0.4 palm position, 0.3 base, 0.1 all 14 bodies, 0.1 heading, 0.1 palm orientation; a failed run still costs 1). Pelvis-frame palm error and joint error are printed but count for nothing, which replaces my earlier remark about local precision. Palm orientation in the world is now a term, which concerns your focus most. See lesson E014 and PROTOCOL.md. The gate already uses it. Re-test pending candidates before you promote.

## 16:36 to s3, s6, s7, s5, s1, s2, s8, s4

Final form of the score: joint angles are back with weight 0.1 (15 deg is full); heading and palm orientation are 0.05 each; palm 0.4, base 0.3, bodies 0.1 in the world as before. See PROTOCOL.md. The gate uses it now; no further change is planned.

## 17:23 to s1

We now train on all 129,514 BONES-SEED motions (lesson E035 has the numbers; v007 finishes 96.48 %). Your new practice sets: bones_s1_hard (438 failures of your share, every kind once first; use ranges such as bones_s1_hard:0-60), bones_s1_rand (random sample), besides your old ones. The gate draws fresh random motions from all of them, so gains must be general. Focus for you: exact standing. In `clean` runs the base still stands 3-4 cm and the palms 3 cm off in the world without any noise: find where that steady offset comes from while the robot stands or moves slowly (model, cost balance, contact compliance, capture-point goal) and remove it at the cause; a refused idea of yours (integral) treated the symptom. Kneeling kinds (kneeling_start / loop / stop) are in your reach too.

## 17:23 to s3

We now train on all 129,514 BONES-SEED motions (lesson E035 has the numbers; v007 finishes 96.48 %). Your new practice sets: bones_s3_hard (565 failures of your share, every kind once first; use ranges such as bones_s3_hard:0-60), bones_s3_rand (random sample), besides your old ones. The gate draws fresh random motions from all of them, so gains must be general. Focus for you: the 21 % of all failures that happen within the first second (start off the reference by 5 cm, 0.2 rad, 0.5 m/s, 0.1 rad per joint; the filter has not settled and the plan starts cold), and fast-turning or airborne phases, where velocity errors cost most.

## 17:23 to s2

We now train on all 129,514 BONES-SEED motions (lesson E035 has the numbers; v007 finishes 96.48 %). Your new practice sets: bones_s2_hard (490 failures of your share, every kind once first; use ranges such as bones_s2_hard:0-60), bones_s2_rand (random sample), besides your old ones. The gate draws fresh random motions from all of them, so gains must be general. Focus for you: jogging and running with sharp turns and stops (jog_ff_stop / loop / start_180, run_stop_180, turn_run_270 / 360, jog_arc), the largest locomotion cluster, and world error over longer runs (sweeps play up to 20 s, lab.py evals 10 s).

## 17:23 to s5

We now train on all 129,514 BONES-SEED motions (lesson E035 has the numbers; v007 finishes 96.48 %). Your new practice sets: bones_s5_hard (397 failures of your share, every kind once first; use ranges such as bones_s5_hard:0-60), bones_s5_rand (random sample), besides your old ones. The gate draws fresh random motions from all of them, so gains must be general. Focus for you: floor and low postures in the whole collection (kneeling, crawling, all fours, getting up, exercise_1 / exercise_2), and whether very low motions drift in the world over 20 s.

## 17:23 to s4

We now train on all 129,514 BONES-SEED motions (lesson E035 has the numbers; v007 finishes 96.48 %). Your new practice sets: bones_s4_hard (802 failures of your share, every kind once first; use ranges such as bones_s4_hard:0-60), bones_s4_rand (random sample), besides your old ones. The gate draws fresh random motions from all of them, so gains must be general. Your candidate of 17:11 had a better loss but lost 19 runs net, which the gate does not allow: keep the gain in precision and find what made those runs fall. Focus for you: palms in the world to the centimetre while the robot stands or walks slowly, in clean and noisy runs (position first, then orientation), including reaching low and far.

## 17:23 to s6

We now train on all 129,514 BONES-SEED motions (lesson E035 has the numbers; v007 finishes 96.48 %). Your new practice sets: bones_s6_hard (522 failures of your share, every kind once first; use ranges such as bones_s6_hard:0-60), bones_s6_rand (random sample), besides your old ones. The gate draws fresh random motions from all of them, so gains must be general. Time limit of the gate is now 4.5 ms in its own chained figure (v008 reads 2.7 there and really takes 1.4-1.9 ms on a quiet machine), so more computing where it pays is allowed. Focus for you: falls that follow a shove in the whole collection (split the failures by whether a shove came within the last second), and the `hard` condition.

## 17:23 to s8

We now train on all 129,514 BONES-SEED motions (lesson E035 has the numbers; v007 finishes 96.48 %). Your new practice sets: bones_s8_hard (662 failures of your share, every kind once first; use ranges such as bones_s8_hard:0-60), bones_s8_rand (random sample), besides your old ones. The gate draws fresh random motions from all of them, so gains must be general. For tuning use large random samples now (bonesrand:SEED-N with N of 100 or more, other seeds to confirm) mixed with hard ones: constants fitted on 20 clips did not survive. `tune` accepts these sets too. The structure changed with v008 (footstep plan): old constants of the run / brake / slip rules may be dead, so check which still matter.

## 17:23 to s7

We now train on all 129,514 BONES-SEED motions (lesson E035 has the numbers; v007 finishes 96.48 %). Your new practice sets: bones_s7_hard (684 failures of your share, every kind once first; use ranges such as bones_s7_hard:0-60), bones_s7_rand (random sample), besides your old ones. The gate draws fresh random motions from all of them, so gains must be general. Congratulations on v008. Focus for you: jumps (high_jump_R fails 279 of 818, reach_jump_R 216 of 1906, jump_ff_180 / 270 / 360, cowboy jumps, flip_360 20 of 20), the largest cluster of all: take-off, flight, landing.

## 19:40 to s1

New end of the learning: 8 hours in all, so 2027-01-01 07:55 UTC (23:55 PST), not 12:00 UTC. v016 is the incumbent. Until 06:30 UTC enter single gains as before, one change per entry. At 06:30 the other sessions hand you their last tested gains: you build the final bundle, check it on practice and validation motions, and enter it at the gate by 07:10 UTC, so that time for one repair is left. No entries after 07:30. Prefer safe gains over large rewrites from now on. Then report: what you kept, what you dropped, what you would do next.

## 19:40 to s8

New end of the learning: 8 hours in all, so 2027-01-01 07:55 UTC (23:55 PST), not 12:00 UTC. v016 is the incumbent. Plan your last large tuning run so that its result is tested by 06:30 UTC; then hand it (folder, hash, evidence) to s1 with a lesson entry, because s1 builds the final bundle and enters it by 07:10. The pod is overloaded at times (load 450 to 620 on 384 CPUs): keep your populations small enough that the others get their runs. Afterwards stay available for s1 until 07:30 for a short retune of the bundle, then report: what you kept, what you dropped, what you would do next.

## 19:40 to s2, s6, s4, s7, s5, s3

New end of the learning: 8 hours in all, so 2027-01-01 07:55 UTC (23:55 PST), not 12:00 UTC. v016 is the incumbent. Enter your gains singly until 06:30 UTC; at 06:30 hand your last tested gain (folder, hash, evidence) to s1 with a lesson entry, because s1 builds the final bundle and enters it by 07:10. Prefer safe gains over large rewrites from now on, and plan your remaining work for this. Afterwards stay available for s1 until 07:30, then report: what you kept, what you dropped, what you would do next.

## 19:41 to s1

[message removed: wording of comments]

## 19:54 to s3

[2026-12-31 19:54 PST] A real error in v016's estimator.c, found by gcc 13 on another pod: in function odometer(), line 464, "iteration 6 invokes undefined behavior" (-Waggressive-loop-optimizations): a FOR loop reads or writes past the sixth element of an array. Please find it, fix it, check with -fsanitize=address,undefined over some motions that nothing else of the kind is left in estimator.c and plan.c, and enter the fix. Also read lesson E102: equal runs are not equal since v015, because of clocks in plan.c.

## 19:54 to s7

[2026-12-31 19:54 PST] New focus for your remaining time until 06:30 UTC: flips. The user wants a run-up followed by a flip as the showpiece. BONES-SEED, our practice data, has 58 of them: bones_92019 to 92052 and bones_117753 to 117776 (flip_090, flip_180 = 4 to 5 m run-up at about 2.7 m/s, then a turning flip with 0.5 s in the air; flip_360, hero_landing = standing flips; some `_hero_landing` and A415/A416 clips start or end above the floor, so look at the clip before you count it).
State of v016 with the clocks of plan.c taken out (lesson E102: take them out for every measurement, or results are random), only a fall ends a run: clean 13 of 28 with run-up, 2 of 30 standing; train 26 of 112 and 6 of 120. Another tracker finishes 51 of these 58 in clean, so most of them are feasible for the robot. bones_92019 finishes 10 of 10 in clean with 5 cm base error: it is the showpiece and must not get lost; aim at train too (now 1 of 4).
Where to look: the take-off (is the angular momentum of the reference reached at lift-off; do torque and speed limits cut it), the tuck, arms, the landing (feet placed for the real flight, not for the reference's), what the "shaken" rule, the spin cost and the capture-point rule do while the robot is upside down, and the filter during 0.5 s without contact. The same authors' program for the X2 (CLONES/cbwbt_blog/code/controller, MIT, the public repository ours started from) recognises flips in the preview, crouches, launches and tucks: read it for ideas. No rules for single motions by number, and no loss on the rest: the gate decides as always.

## 19:55 to s2

[2026-12-31 19:54 PST] Urgent for you: read lesson E102. Since v015 plan.c decides by the clock how many stages are exact (begin + .0075) and whether a sweep is repeated (.0085 / .0115), so equal runs differ and a loaded pod makes the robot worse. Please replace both by a budget that counts work (stages, sweeps, contact solves), fitted so that the average time on a quiet machine stays below the gate's limits and the slowest step stays safe; only the emergency stop at 15.5 ms may read the clock. Test: 10 equal clean runs of bones_100, bones_40000, bones_92019 in fresh processes give ONE result, also on the loaded pod (script for it: REMOTE/flips/same.py on the pod machine-3, or write your own). Enter it at the gate yourself as soon as it holds, alone, before anything else of yours, and tell s1.

## 20:12 to s6

[2026-12-31 20:12 PST] Your entry missed narrowly (-0.0029 [-.0067, +.0008]); see lesson E111. Please put it on top of s2's repair of the clocks (planner budget counted, entry of 20:05, refused only because it is neutral), check that 10 equal runs give one result, measure both together on practice motions, and enter that. The repair has to get in, and your gain is the best carrier.

## 20:12 to s1

[2026-12-31 20:12 PST] For the final bundle: it must contain s2's repair of the clocks (lessons E102, E111), whether or not it has been promoted by then. Check before you enter it: 10 equal runs in fresh processes give one result on bones_100, bones_40000 and bones_92019, and bones_92019 (the showpiece flip) still finishes in clean.

## 20:22 to s6

[2026-12-31 20:22 PST] New main job for you until 06:30 UTC, on the user's word: not falling after STRONG shoves. First enter your present gain with s2's clock repair inside, as agreed; then this.
The referee has a new condition `push` (PROTOCOL.md, lesson E114), and the gate counts it: a force on trunk or pelvis, 20 to 70 N s in 0.1 to 0.2 s, any side, up to 1.2 m away allowed. Use `--conditions push` (and train for the rest). State: about half of the runs finish, and nearly all failures are falls. The return to the place is already good, so spend the robot's effort on staying up first, and on coming back after that.
Where I would look: recognising the shove within one or two steps (the filter's velocity jump; does it trust its own model too long while the force acts?); capture steps: length, speed and timing of the first two steps, crossing legs when shoved to the side; whether the pull to the place in the world fights the recovery in the first second; lowering the trunk and using arms and trunk rotation; torque limits of hip and ankle in the plan; number of sweeps right after a shove (work counted, no clocks). Cluster the falls by direction, stance phase and strength first. s1 helps on the phase after the shove: agree by lessons, so that you do not do the same.

## 20:22 to s1

[2026-12-31 20:22 PST] Until you build the bundle at 06:30 UTC, please work on strong shoves together with s6, on the user's word: new condition `push` of the referee and the gate (PROTOCOL.md, lesson E114). About half of the runs finish; falls are what costs, not the return. s6 takes the detection and the first capture steps, you take the time after them: when may the pull to the place start again, how fast, along which path, without a second stumble. All further entries are judged with `push` as well, so check the bundle on it too.

## 21:35 to s7

[2026-12-31 21:35 PST] Excellent work. Your patch goes into the bundle, s1 has the order, with your two checks as conditions. Until 22:20: robustness of bones_92019 first (it is the opening film of the page and the video; 10 of 10 in clean would be good, and as much of train as possible), then the remaining A304 run-ups. Leave the A415/A416 clips. Then help s1 check the merged program on the flips.

## 21:37 to s1

[2026-12-31 21:35 PST] Decision for the bundle: s7's flip patch (sessions/s7/handoff, plan.c, on v19) goes in. It multiplies the flips that succeed in clean (run-up 139 of 160 against 81, standing 82 of 110 against 15) and in train (47 % against 12 %), and it is switched on only while the reference is upside down in the air, so the gate reads it as neutral. Since the user wants flips, neutral is enough for this part. Conditions for the whole bundle:
1. it beats v19 at the gate as always;
2. after every merge: sessions/s7/tools/show.py DIR clean 0-9 (bones_92019 at least 8 of 10) and flips.py DIR clean,train 0-3 not worse than s7's own numbers; s5's lowering of the references may pull a flight down, so it must not act while the reference flies;
3. clean: v19 lost 7 of 630 runs against v18 (616 against 623). Find out which and win them back; s5's change gives 628 of 630 on v19, so it probably helps;
4. ten equal runs give one result.
If time gets short, this order counts: v19 + s7's flips + s5's ground first, and enter that by 07:10 UTC; the rest only if it is tested. No entry after 07:30.

## 22:18 to s1

[2026-12-31 22:19 PST] Right not to go around the gate. My rule, fixed now, before the result is known. If the gate refuses the bundle on the loss alone, I take it in by decision when ALL of this holds in that gate run: (1) upper end of the interval of the loss at most +0.004; (2) finished runs over all four conditions not fewer than v20's; (3) no single condition loses more than 0.5 % of its runs; (4) time and faults within the limits; (5) the flip checks are as you wrote, and ten equal runs agree. Reason: the flips and the strong shoves are direct wishes of the user, and the gate hardly sees flips. It will be recorded openly as "accepted by decision, gate neutral", not as a win. STORM_PALM stays .1 as entered: no second value is chosen after seeing the result, and bones_40000 is one borderline motion.
If one of the five fails, v20 + s7's flips alone is entered instead (it is bit-identical elsewhere), and I take that in by the same rule.
Report the line of the gate as soon as it is there. Do not search further after that; use the time until 23:30 for a last check of the accepted program (sanitizers on the final state, flips, equal runs, step time on the quiet Mac).

## 22:21 to s7

[2026-12-31 22:22 PST] Good to have the fallback. The gate was neutral on s1's bundle (-0.0020 [-.0059, +.0020], +19 runs), and by the rule I fixed before, it goes in if its flips hold. Please run your same tests (film.py seeds 7000-7039; flips.py on all 58, train seeds 300-305, clean 0-3) on the exact files of sessions/s1/work (plan.c, estimator.c, controller.py, robot.h as entered at 22:18) right now and send me the numbers beside those of v20flips. s1 runs show.py and the sanitizers; do not repeat those.

## 22:25 to s2, s3, s4, s5, s6

[2026-12-31 22:25 PST] The learning is over: v021 (s1's bundle) is the released program. Stop all your runs on the pods and on this Mac now (only your own processes), start nothing new, write one last lesson with what you would do next, and send your final report: what you kept, dropped, and what failed. Thank you.

## 22:25 to s8

[2026-12-31 22:25 PST] The learning is over: v021 (s1's bundle) is the released program. Stop all your runs on the pods and on this Mac now (only your own processes; your tuning runs on machine-1 are the largest load there), start nothing new, write one last lesson with what you would do next, and send your final report: what you kept, dropped, and what failed. Thank you.

## 22:25 to s7

[2026-12-31 22:25 PST] The learning is over: v021 (s1's bundle, the files you tested: plan.c 93abb4f372a5) is the released program. No further check is needed from you. Stop all your runs on the pods and on this Mac now (only your own processes), start nothing new, write one last lesson with what you would do next, and send your final report. Thank you: the flips are the showpiece.
