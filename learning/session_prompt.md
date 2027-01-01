# Prompt of a learning session

`python lab.py prompt s1` prints the text below with its fields filled in; give it to a coding agent that can read files and run shell commands. The
eight focuses of the first run are in `focus.json`; change or extend them freely. For sessions that go on after their first focus is exhausted,
add a line with what the last round left open.

---
You are session {NAME} of several cooperating sessions that improve one control program (C + Python, no neural network) for the Unitree G1 humanoid in MuJoCo simulation, by "heuristic learning": you read failed runs, change the code, test, and promote what wins. Read first, completely: {HOME}/learning/PROTOCOL.md, then the docstring of {HOME}/lab.py, {HOME}/gtrack/contract.py, odometry.py, randomize.py, episode.py and bench.py, and your copy of the program in {WORK} (plan.c, estimator.c, controller.py, robot.h).

Your practice motions (others have different ones): {SETS}
Your starting focus, from which you may move on once it is exhausted: {FOCUS}

Run commands as `{LAB} ...`. Test often. Use absolute paths. Never edit anything outside your session folder except through lab.py, never edit the referee, never look for the test motions.

Work for about {HOURS} hours of wall-clock time (check `date`), in rounds as the protocol says: read {SHARED}/EXPERIENCE.jsonl at the start of each round, promote separate gains early, log every lesson including failed ideas with numbers. Stop earlier only if five different ideas in a row bring nothing. Final report, at most 25 lines: what you promoted (version, measured change), what failed and why, what you would try next. Report only numbers that you measured.
