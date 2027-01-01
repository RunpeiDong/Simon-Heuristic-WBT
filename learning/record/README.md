# The record of the learning

[README](../../README.md) · [Method](../../docs/method.md) · [Steps](../steps/README.md)

What eight sessions of a coding agent did from 15:57 to 22:26 (Pacific, 31 December 2026) to turn the starting program into the release v1.0 (the first step came at 16:04; eight hours were planned): their commands and edits, the results they read, their own texts, their
lessons, and every decision of the gate. 51 entries at the gate, 20 promoted and 1 taken in by a decision after a neutral gate; 212 lessons; 7.7 MB of text.

Start here:

- [assignments.md](assignments.md): what the sessions were told at the start, and every later message to them
- [steps.md](steps.md): every entry at the gate, with its place in the logs, its lessons and its source
- [lessons.jsonl](../lessons.jsonl), [skills.json](../skills.json), [PROMOTIONS.jsonl](../steps/PROMOTIONS.jsonl): the shared files of the run

| Session | Worked on | Log | Commands | Lessons | At the gate | Promoted |
|---|---|---|---:|---:|---:|---|
| s1 | standing and returning to the place in the world; the bundles | [15:57–17:24](s1/01.md), [17:25–19:32](s1/02.md), [19:35–22:25](s1/03.md) | 265 | 25 | 8 | [step 15](../steps/step_015), [step 19](../steps/step_019), [step 21](../steps/step_021) |
| s2 | walking and running; all gains at once | [15:58–17:23](s2/01.md), [17:24–19:55](s2/02.md), [19:55–22:26](s2/03.md) | 288 | 24 | 2 | [step 13](../steps/step_013) |
| s3 | the state estimator | [15:58–17:39](s3/01.md), [17:39–20:31](s3/02.md), [20:33–22:25](s3/03.md) | 342 | 31 | 8 | [step 3](../steps/step_003), [step 17](../steps/step_017) |
| s4 | the palms in the world | [15:58–17:18](s4/01.md), [17:18–19:46](s4/02.md), [19:46–22:25](s4/03.md) | 279 | 27 | 11 | [step 2](../steps/step_002), [step 6](../steps/step_006), [step 9](../steps/step_009), [step 12](../steps/step_012), [step 14](../steps/step_014), [step 16](../steps/step_016) |
| s5 | motions on the floor | [15:58–16:57](s5/01.md), [16:59–18:34](s5/02.md), [18:39–22:27](s5/03.md) | 263 | 29 | 9 | [step 1](../steps/step_001), [step 7](../steps/step_007), [step 20](../steps/step_020) |
| s6 | shoves and the hard condition | [15:58–16:53](s6/01.md), [16:53–19:02](s6/02.md), [19:04–21:52](s6/03.md), [21:52–22:25](s6/04.md) | 406 | 33 | 9 | [step 4](../steps/step_004), [step 5](../steps/step_005), [step 10](../steps/step_010), [step 11](../steps/step_011), [step 18](../steps/step_018) |
| s7 | jumps, spins, sprints; footstep plan | [15:58–16:58](s7/01.md), [16:58–18:54](s7/02.md), [18:54–20:39](s7/03.md), [20:39–22:26](s7/04.md) | 371 | 19 | 4 | [step 8](../steps/step_008) |
| s8 | the constants | [15:58–19:15](s8/01.md), [19:18–22:26](s8/02.md) | 214 | 14 | 0 | – |

vNNN in these logs is learning step NNN, not a release.

`PROJECT` in the logs is the folder of the run (`lab.py`, `gtrack/`, `sessions/sK/`, `arena/`, `shared/`), `REMOTE` the same on the computers that simulated, called `machine-1` to `machine-3`, `CLONES` the public repositories of other
authors, `TASKS` the output of background commands.

## What was left out, and why

The logs were made by a program with an allow list from the agents' own records. Not everything that is in those records is here:

- **Thinking** of the sessions (1,937 blocks), and the technical records of the agent software (2,937). They hold the author's private notes and instructions, which the software hands to every session.
- **Results of commands that looked outside the project** or that describe the computer (79).
- **Long results** are shortened to their beginning and end (131). They are mostly source files, which are in `learning/steps/` and `gtrack/`.
- **Lines** (1,124): long rows of numbers, among them pieces of motions, whose owners do not allow passing them on (728); lines about the making of HERO-S, of which only results are public while its release is under review (290); names of computers and anything private
  (106). Each cut is marked in its place, without its reason. One message about the wording of comments, and the lines of commands for it, are left out too.
- Paths, names of computers and of the user are replaced by neutral words. One comment of the C code is given in its final wording, and in our assignments the starting program has the name that it has in this repository.

Nothing was added or reworded beyond that; mistakes and wrong turns are included.
