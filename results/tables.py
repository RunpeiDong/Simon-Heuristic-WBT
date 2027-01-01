"""Writes the results from the JSON files of this folder: key numbers and the short tables into README.md, all tables into results/README.md.

    python results/tables.py            (python results/tables.py --check: fail if a table is not the one of the files)

The best value of every column is bold. Errors are in the world frame, in cm and degrees.
"""
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SETS = dict(lafan="LAFAN1", everyday="BONES-SEED, everyday", floor="BONES-SEED, on the floor", cartwheel="Cartwheels",
            locomotion="Locomotion", manipulation="Manipulation", ground="Ground", dance="Dance")
NEWLINE = "\n"


def read(name):
    return json.loads((HERE / f"{name}.json").read_text())


def table(rows, columns):
    """columns: (title, function of a row, decimals, +1 if more is better, -1 if less is better, 0 for text). A missing value is a dash."""
    lines = ["| " + " | ".join(c[0] for c in columns) + " |", "|" + "|".join("---" if c[3] == 0 else "---:" for c in columns) + "|"]
    values = [[c[1](r) for c in columns] for r in rows]
    best = [None if c[3] == 0 else (max if c[3] > 0 else min)((v[i] for v in values if v[i] is not None), default=None) for i, c in enumerate(columns)]
    for row in values:
        cells = []
        for v, c, b in zip(row, columns, best):
            text = "–" if v is None else v if c[3] == 0 else f"{v:.{c[2]}f}"
            cells.append(f"**{text}**" if b is not None and v is not None and text == f"{b:.{c[2]}f}" else text)
        lines.append("| " + " | ".join(cells) + " |")
    return NEWLINE.join(lines)


name, position = ("Tracker", lambda r: r["name"], 0, 0), ("Reads position", lambda r: "yes" if r["reads_position"] else "no", 0, 0)
field = lambda title, key, digits=1, sign=-1: (title, lambda r: r.get(key), digits, sign)
share = lambda title, key: (title, lambda r: 100 * r[key] / r["runs"], 1, 1)
world = [field("Base cm", "base_cm"), field("Palms cm", "palms_cm"), field("14 bodies cm", "bodies_cm"), field("Heading deg", "heading_deg")]


def mark(d):
    """Whose numbers these are: the release, or in a preview the step of the learning that was measured."""
    if not d["preview"]:
        return "v1.0."
    return "**Preview**" + ("." if d["step"] is None else f", measured with learning step {d['step']}.")


def numbers():
    """The cells under the opening picture: a number, what it is, and under which condition it was measured."""
    a, r, f, t = read("bones_seed_all"), read("reach"), read("flips"), read("step_time")
    reach = {x["base"]: x for x in r["rows"] if (x["tracker"], x["suite"]) == ("ours", "ee_reach")}
    flips = {x["condition"]: x for x in f["rows"]}
    cells = [(f"{100 * a['finished'] / a['motions']:.1f} %", f"of {a['motions']:,} motions finished", "practice data, hidden disturbances"),
             (f"{a['base_cm']:.1f} cm", "base error in the world", "the same runs, mean of the finished"),
             (f"{a['palms_cm']:.1f} cm", "palm error in the world", "the same runs, mean of the finished"),
             (f"{reach['true']['success']} of {reach['true']['runs']}", "reaches within 3 cm", f"held out, exact base; {reach['measured']['success']} with odometry errors"),
             (f"{flips['clean']['finished']} of {flips['clean']['runs']}", "flips without a fall", f"practice data, nominal robot; {flips['train']['finished']} of {flips['train']['runs']} disturbed"),
             (f"{t['median_ms']:.1f} ms", "per step, of 20 ms", f"one laptop core, median; slowest {t['slowest_ms']:.1f} ms")]
    rows = ["".join(f'\n<td align="center" width="33%"><b>{n}</b><br>{what}<br><sub>{how}</sub></td>' for n, what, how in cells[i:i + 3]) for i in (0, 3)]
    mark = "Preview. " if any(x["preview"] for x in (a, r, f, t)) else ""
    return '<table align="center">\n' + "\n".join(f"<tr>{x}\n</tr>" for x in rows) + f'\n</table>\n<p align="center"><sub>{mark}All in simulation.</sub></p>'


def bones(condition):
    flat = [dict(r, **r[condition]) for r in read("bones_seed")["rows"]]
    return table(flat, [name, position, share("No fall %", "finished"), *world, field("Palm orientation deg", "palm_deg"), field("Joints deg", "joint_deg")])


def spread(v, interval, digits=0, unit=""):
    """A value with its 95 % interval, kept on one line."""
    return f"{v:.{digits}f}{unit} [{interval[0]:.{digits}f}, {interval[1]:.{digits}f}]".replace(" ", "\u00a0")


def pushed(rows, columns):
    """columns: (title, function of a row that gives a value and its interval). More is better in all of them; the best value is bold."""
    values = [[f(r) for _, f in columns] for r in rows]
    best = [max(v[i][0] for v in values) for i in range(len(columns))]
    texts = [[f"**{spread(*c)}**" if c[0] == b else spread(*c) for c, b in zip(v, best)] for v in values]
    return table([dict(r, texts=x) for r, x in zip(rows, texts)], [name, position, *((c[0], lambda r, i=i: r["texts"][i], 0, 0) for i, c in enumerate(columns))])


def percent(key, impulse):
    return lambda r: (100 * (r[key][impulse]["finished"] / r[key][impulse]["runs"]), r[key][impulse]["interval"])


half = ("Half of the runs fall at, N·s", lambda r: (r["half_fall"], r["half_fall_interval"]))


def pushes_short():
    rows = read("pushes")["rows"]
    return f"""One push on the torso, 800 runs per strength on 50 test motions, with hidden disturbances. In percent of all runs, 3 s after a push of 40 N·s (400 N for 0.1 s); in place: within 10 cm of the reference in the world. In brackets 95 % intervals.

{pushed(rows, [("Up and in place %", percent("in_place", "40")), ("Still up %", percent("up", "40")), half])}

**MimicNow is the hardest to push over**; ours comes back to its place most often. A tracker that does not read its position cannot know that it was moved: without any push those four are in place in only {min(round(percent("in_place", "0")(r)[0]) for r in rows if not r["reads_position"])} to {max(round(percent("in_place", "0")(r)[0]) for r in rows if not r["reads_position"])} % of the runs."""


def pushes_full():
    d = read("pushes")
    rows, strengths = d["rows"], list(d["rows"][0]["up"])
    flat = lambda key: [dict(r, **{s: 100 * (r[key][s]["finished"] / r[key][s]["runs"]) for s in strengths}) for r in rows]
    kind = lambda k: (k.capitalize(), lambda r: "above 120" if r["half_fall_by_kind"][k] is None else f"{r['half_fall_by_kind'][k]:.0f}", 0, 0)
    return ["## Pushed", f"{mark(d)} {d['about']} The script of this test is not part of this repository.", "### 3 s after a push of 40 N·s",
            pushed(rows, [("In place without a push %", percent("in_place", "0")), ("Up and in place %", percent("in_place", "40")), ("Still up %", percent("up", "40")), half]),
            "**MimicNow is the hardest to push over.** Four trackers have no input for their position and cannot know that they were moved; most of their runs are not in place even without a push. The impulse at which half of the runs fall is 0 where more than half fall unpushed.",
            "### Still up, %, by impulse in N·s", table(flat("up"), [name, *(field(s, s, 0, 1) for s in strengths)]),
            "### Up and in place, %, by impulse in N·s", table(flat("in_place"), [name, *(field(s, s, 0, 1) for s in strengths)]),
            "### Back and staying", """This is another measure than being in place at 3 s. In place looks at one moment and at all runs, fallen ones too. Back and staying looks only at the runs that stay up after 40 N·s: from some moment on, the base stays within 10 cm of the reference until the 3 s are over.
Every tracker is up in other runs, so its share is one of a different selection.""",
            table([dict(r, n=r["back_40"]["runs"], share=r["back_40"]["share"]) for r in rows], [name, ("Runs still up, of 800", lambda r: str(r["n"]), 0, 0), field("Back and staying %", "share", 0, 1)]),
            "### Impulse at which half of the runs fall, N·s, by kind of motion", table(rows, [name, *(kind(k) for k in rows[0]["half_fall_by_kind"])])]


def short():
    d = read("bones_seed")
    flat = [dict(r, **r["train"]) for r in d["rows"]]
    title = "**Preview.** " if d["preview"] else ""
    return f"""{title}Every fourth of the 129,514 standard motions of BONES-SEED with all hidden disturbances, one run each; only a fall ends a run. Means over the runs without a fall, in the world, in cm and degrees.

{table(flat, [name, position, share("No fall %", "finished"), field("Base", "base_cm"), field("Palms", "palms_cm"), field("14 bodies", "bodies_cm"), field("Heading", "heading_deg"), field("Joints", "joint_deg")])}"""


def full():
    d, y, e, l = read("bones_seed"), read("cbwbt_benchmark"), read("reach"), read("leaderboard")
    out = ["# Results", "[README](../README.md) · [Method](../docs/method.md) · [Other trackers](../docs/trackers.md)", "Written by `python results/tables.py` from the JSON files of this folder. The best value of every column is bold. HERO-S: results only. Its weights are not released yet; the release is still under review at the authors' institution.",
           "## All kinds of motion of BONES-SEED", f"{mark(d)} {d['about']}", "### `train`: with all hidden disturbances", bones("train"), "### `clean`: nominal robot, exact sensors", bones("clean"),
           (lambda a: f"**All {a['motions']:,} standard motions**, `train`, with the 0.5 m limit: {100 * a['finished'] / a['motions']:.1f} % finished, {a['fell']:,} fell, {a['away']:,} went too far away; base {a['base_cm']:.1f} cm, palms {a['palms_cm']:.1f} cm.")(read("bones_seed_all")),
           "## The benchmark of Xie, Wang, & Yue", f"{mark(y)} {y['about']}"]
    for test in ("sim", "hard"):
        for s in dict.fromkeys(r["set"] for r in y["rows"]):
            rows = [r for r in y["rows"] if (r["test"], r["set"]) == (test, s)]
            out += [f"### `{test}`, {SETS[s.split('_')[1]]}, {rows[0]['runs']} runs", table(rows, [name, position, share("Finished %", "finished"), *world, field("Joints deg", "joint_deg")])]
    out += ["## Reaching with one hand", f"{mark(e)} {e['about']}"]
    for suite, title in (("ee_reach", "EE Reach"), ("low_reach", "Low Reach")):
        for base in ("true", "measured"):
            rows = [r for r in e["rows"] if (r["suite"], r["base"]) == (suite, base)]
            out += [f"### {title}, {base} base position", table(rows, [name, position, share("Success %", "success"), field("Palm cm", "palm_cm", 2), field("Base cm", "base_cm", 2), field("Palm orientation deg", "palm_deg")])]
    out += pushes_full()
    out += ["## Motions of the public leaderboard", f"{mark(l)} {l['about']}"]
    for s in dict.fromkeys(r["set"] for r in l["rows"]):
        rows = [r for r in l["rows"] if r["set"] == s]
        out += [f"### {SETS[s]}, {rows[0]['runs']} motions", table(rows, [name, position, field("Failed", "failed", 0), field("Progress %", "progress", 1, 1), world[0], field("Base at the end cm", "base_end_cm"), *world[1:]])]
    return "\n\n".join(out + repaired()) + "\n"


def repaired():
    """The second table of the leaderboard's motions, below the official ones."""
    if not (HERE / "leaderboard_repaired.json").exists():
        return []
    d = read("leaderboard_repaired")
    ours, parent = (next(r for r in d["rows"] if r["tracker"] == t) for t in ("ours", "cbwbt"))
    change = lambda title, get: (title, lambda r: f"{get(r)['failed_official']}\u00a0→\u00a0{get(r)['failed']}", 0, 0)
    sets = [change(SETS[s], lambda r, s=s: r["sets"][s]) for s in ours["sets"]]
    return ["### A second look: the same with the broken last frames repaired",
            f"""**The official result stays the one above.** We found this because of our own failures: in {d['files_repaired']} of the {ours['runs']} published files the last frame does not belong to the motion, the pelvis jumps by up to 15 m in 1/120 s.
A tracker that plans ahead sees that frame coming and acts on it. So we repeated the runs of six trackers on a copy in which the last good frame is held, the same repair for all. It helps only the two programs that plan, and ours most:
{ours['failed_official']} → {ours['failed']} failures for ours, {parent['failed_official']} → {parent['failed']} for Xie, Wang, & Yue. The other four fail exactly as often as before.""",
            "Failures, published files → repaired copy; the errors are those on the copy, means over all motions up to a failure.",
            table(d["rows"], [name, change(f"All {ours['runs']}", lambda r: r), *sets, field("Progress %", "progress", 1, 1), world[0], field("Base at the end cm", "base_end_cm"), world[1]]),
            "How the frames were found and repaired: [leaderboard/README.md](../leaderboard/README.md#broken-last-frames)."]


def main():
    readme = HERE.parent / "README.md"
    old = readme.read_text()
    new = old
    for mark, text in (("numbers", numbers()), ("results", short()), ("pushes", pushes_short())):
        new, count = re.subn(rf"(<!-- {mark} -->).*?(<!-- /{mark} -->)", lambda m: f"{m[1]}\n{text}\n{m[2]}", new, flags=re.S)
        assert count == 1, f"README.md has lost the marks of {mark}"
    if "--check" in sys.argv:
        ok = new == old and (HERE / "README.md").read_text() == full()
        raise SystemExit(0 if ok else "the tables are not those of the result files: run python results/tables.py")
    readme.write_text(new)
    (HERE / "README.md").write_text(full())


if __name__ == "__main__":
    main()
