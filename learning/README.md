# The learning method

[README](../README.md) · [Method](../docs/method.md)

| File | |
|---|---|
| `PROTOCOL.md` | what every session reads first: goal, inputs, score, rounds, rules |
| `session_prompt.md`, `focus.json` | the text that starts a session, and the eight starting focuses; `python lab.py prompt s1` fills them in |
| `gate.json` | rules of the gate: validation lists, number of fresh motions, limits |
| `gate_example.json` | a toy gate on the example motion |
| [`steps/`](steps/README.md) | the intermediate programs of the learning, each with its session, result at the gate and lessons; every decision of the gate |
| `lessons.jsonl` | the shared experience of the first run, in order: lesson, evidence, session, step it was found on |
| `skills.json` | the shared skill library of the first run |
| [`record/`](record/README.md) | the whole record of the first run: what the sessions were told, every command, result and decision |
| `tools/` | `variants.py`: several settings of one program; `ablate.py`: what each hidden disturbance costs; `design.py`: all constants at once by a random design; `steps.py`: the table of the steps |

[docs/method.md](../docs/method.md) explains how it fits together. The lessons are the sessions' own words, kept as they were written; wrong ones are corrected by later ones (E063 corrects E061, E085 corrects E074). Paths such
as `sessions/s3/tools/` in them mean working files of that run, which appear in the record as they were written; the methods that proved most useful were written anew in `tools/`.

A new run starts with empty lessons. To give it the old ones, copy `lessons.jsonl` to `runs/lab/shared/EXPERIENCE.jsonl` and `skills.json` to `runs/lab/shared/SKILL_LIBRARY.json` after `lab.py init`.
