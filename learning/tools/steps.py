"""Writes learning/steps/README.md, and into every step_NNN/STEP.json its result at the gate and its lessons.   python learning/tools/steps.py"""
import datetime as dt
import json
from pathlib import Path

LEARNING = Path(__file__).resolve().parents[1]
STEPS = LEARNING / "steps"
HEAD = """# The intermediate programs of the learning

[README](../../README.md) · [Method](../../docs/method.md) · [Record](../record/README.md)

Written by `python learning/tools/steps.py`. Each folder holds a complete program: `python -m gtrack.play learning/steps/step_003 example`. `STEP.json` has its session, its result at
the gate, its lessons and the hash of its sources as they are here: two comments of the C code were reworded afterwards, nothing else. `PROMOTIONS.jsonl` has every decision of the gate, refusals included, with the errors per condition. The release is in `controller/`.

Loss: change against the step before, on the same motions and draws, with its 95 % interval; negative is better. Base and palms: errors in the world of the finished `train` runs
of the gate, cm. The gate changed on the way: from step 5 on the score counts errors in the world only; at steps 8 and 15 more motions came in, mostly random ones, which are easier than
the validation lists; and at 20:25 a fourth condition with strong shoves. Losses of different gates cannot be compared.

| Step | Session | What changed | Loss | Runs of the gate | Finished `train` | Base | Palms | Lessons |
|---|---|---|---:|---:|---:|---:|---:|---|
"""


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def lessons_near(gates, lessons):
    """{step: numbers of the lessons that its session wrote around the decision, from 5 minutes before to 1 hour after it}"""
    at = dt.datetime.fromisoformat(gates[0]["time"])
    day, before, times = at.date(), None, []
    for x in lessons:
        t = dt.datetime.combine(day, dt.time.fromisoformat(x["time"]))
        if before and t < before - dt.timedelta(hours=6):  # past midnight
            day, t = day + dt.timedelta(days=1), t + dt.timedelta(days=1)
        before = t
        times.append(t)
    near = lambda g: [x["id"] for x, t in zip(lessons, times) if x["session"] == g["session"] and
                      dt.timedelta(minutes=-5) <= t - dt.datetime.fromisoformat(g["time"]) <= dt.timedelta(hours=1)]
    return {g["step"]: near(g) for g in gates if g["promoted"]}


def main():
    gates, lines = rows(STEPS / "PROMOTIONS.jsonl"), []
    near, results = lessons_near(gates, rows(LEARNING / "lessons.jsonl")), {g["step"]: g for g in gates if g["promoted"]}
    for folder in sorted(STEPS.glob("step_*")):
        info = json.loads((folder / "STEP.json").read_text())
        n, note = info["n"], info["note"].replace("|", "/")
        if n not in results:
            lines.append(f"| {n} | | {note} | | | | | | |")
            continue
        r, train = results[n], results[n]["summary"]["train"]
        info["gate"] = {k: r[k] for k in ("time", "loss", "ci", "runs", "successes", "decision") if k in r}
        info["lessons"] = near[n]
        (folder / "STEP.json").write_text(json.dumps(info, indent=1, ensure_ascii=False) + "\n")
        note += " **Taken in by decision, see below.**" if "decision" in r else ""
        lines.append(f"| {n} | {r['session']} | {note} | {r['loss']:+.4f} [{r['ci'][0]:+.4f}, {r['ci'][1]:+.4f}] | {r['runs']:,} | {100 * train['success'] / train['of']:.1f} % |"
                     f" {train['root_xy_cm']:.1f} | {train['ee_global_cm']:.1f} | {', '.join(near[n])} |")
    decided = [g for g in results.values() if "decision" in g]
    refused = len(gates) - len(results) - len(decided)  # such a candidate has two rows, its refusal and the decision
    text = f"The gate promoted {len(results) - len(decided)} candidates and refused {refused}."
    for g in decided:
        text += f"""

**Step {g['step']} did not win at the gate.** Its interval contains 0, so the gate refused it, and it came in by a decision. The record of the run says: "{g['decision']}". `PROMOTIONS.jsonl` has two
rows for this one attempt, the refusal and the decision. The rule was sent to the session before the result was there ([the messages](../record/assignments.md))."""
    (STEPS / "README.md").write_text(HEAD + "\n".join(lines) + f"\n\n{text}\n")


if __name__ == "__main__":
    main()
