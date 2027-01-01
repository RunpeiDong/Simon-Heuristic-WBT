#!/usr/bin/env python3
"""The lab of the learning sessions: practice, paired comparison with the incumbent, and the gate that replaces it.

    lab.py init [--start controller] [--gate learning/gate.json]   set up a run: first incumbent, rules of the gate, hashes of the referee
    lab.py new sK                          copy the incumbent into sessions/sK/work
    lab.py prompt sK                       the text that starts a coding agent as session sK
    lab.py eval DIR --on SETS [--seeds 0-1] [--conditions train] [--define "NAME=1 OTHER=2"]
                                           run DIR and the incumbent on the same motions and draws; print both and the paired change
    lab.py trace DIR MOTION SEED [--conditions train]    errors of one run over time, to see how it fails
    lab.py tune DIR --params "PALM_GAIN=200:900,ODOM_YAW=.03:.3" --on SETS    cross-entropy search over macros of the C code
    lab.py rebase DIR                      merge the present incumbent's changes into DIR (three-way)
    lab.py promote DIR --session sK --note "what and why"    the gate; replaces the incumbent if DIR wins
    lab.py lesson --session sK --text "..." --evidence "..."          add to shared/EXPERIENCE.jsonl
    lab.py skill --session sK --name N --when "..." --text "..."      add to shared/SKILL_LIBRARY.json
    lab.py status                          the incumbent and the last decisions of the gate

SETS: see gtrack/bench.py, for example practice_lafan:0-20,practice_floor:0-8,bones_s1_hard:0-40,bonesrand:7-200.

Everything of a run lives in runs/lab (or $LAB_DIR): arena/ (incumbent, steps, PROMOTIONS.jsonl), sessions/, shared/. Simulation happens on this
computer with $LAB_WORKERS processes (default: all cores). To use another computer, clone and install the repository there and set
LAB_HOST=user@host, LAB_HOST_DIR (default Simon-Heuristic-WBT) and, if needed, LAB_HOST_PYTHON (default .venv/bin/python); LAB_GATE_HOST sends the
gate to a further one, so that practice does not disturb its time measurements.
"""
import argparse
import contextlib
import fcntl
import hashlib
import io
import json
import os
import random
import re
import shlex
import shutil
import subprocess
import sys
import tarfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HOME = Path(__file__).resolve().parent
LAB = Path(os.environ.get("LAB_DIR", HOME / "runs/lab")).resolve()
ARENA, SESSIONS, SHARED = LAB / "arena", LAB / "sessions", LAB / "shared"
FILES = "controller.py", "plan.c", "estimator.c", "robot.h"
REFEREE = "gtrack/*.py", "cbwbt/*.py", "robots/unitree_g1/*"
SHOW = "root_xy_cm end_root_xy_cm yaw_deg ee_global_cm body_global_cm ee_rot_deg joint_deg ee_local_cm jerk".split()  # the last two are for information


# ---- where the simulations run ------------------------------------------------------------------------------------------------

def digest(folder):
    return hashlib.sha256(b"".join((Path(folder) / f).read_bytes() for f in FILES)).hexdigest()[:16]


def flags(trial):
    """Compiler flags of an experiment, after those that the environment sets for all programs."""
    return f"{os.environ.get('CBWBT_TRIAL', '')} {trial}".strip()


class Local:
    """This computer. Programs are copied before they run, so that a session can go on editing."""

    def ship(self, folder):
        target = LAB / "cand" / digest(folder)
        if not target.exists():
            temp = target.with_name(f"{target.name}.{os.getpid()}.{random.random()}")
            temp.mkdir(parents=True)
            for f in FILES:
                shutil.copy(Path(folder) / f, temp / f)
            with contextlib.suppress(OSError):  # another process was faster
                temp.rename(target)
        return str(target)

    def python(self, *args, trial=""):
        r = subprocess.run(["nice", "-n", "5", sys.executable, *args], cwd=HOME, env=dict(os.environ, CBWBT_TRIAL=flags(trial)), capture_output=True, text=True)
        if r.returncode:
            raise SystemExit(r.stderr[-3000:])
        return r.stdout


class Ssh:
    """A clone of this repository on another computer. Same interface as Local."""

    def __init__(self, host):
        self.host, self.folder = host, os.environ.get("LAB_HOST_DIR", "Simon-Heuristic-WBT")
        self.interpreter = os.environ.get("LAB_HOST_PYTHON", ".venv/bin/python")

    def shell(self, script, data=b""):
        script = f"cd {shlex.quote(self.folder)} && {script}"
        r = subprocess.run(["ssh", self.host, "bash -c " + shlex.quote(script)], input=data, capture_output=True)
        if r.returncode:
            raise SystemExit(f"{self.host}: " + r.stderr.decode()[-3000:])
        return r.stdout.decode()

    def ship(self, folder):
        target, box = f"runs/lab/cand/{digest(folder)}", io.BytesIO()
        with tarfile.open(fileobj=box, mode="w:gz") as t:
            for f in FILES:
                t.add(Path(folder) / f, f)
        self.shell(f"mkdir -p {target} && tar -C {target} -xzf -", box.getvalue())
        return target

    def python(self, *args, trial=""):
        return self.shell(f"CBWBT_TRIAL={shlex.quote(flags(trial))} nice -n 5 {self.interpreter} {shlex.join(args)}")


def machine(gate=False):
    host = os.environ.get("LAB_GATE_HOST") if gate else None
    host = host or os.environ.get("LAB_HOST")
    return Ssh(host) if host else Local()


def workers(where):
    return int(os.environ.get("LAB_WORKERS") or where.python("-c", "import os; print(os.cpu_count())"))


def bench(where, program, on, seeds, conditions, count, define=""):
    out = where.python("-m", "gtrack.bench", f"program:{program}", "--on", on, "--seeds", seeds, "--conditions", conditions, "--workers", str(max(1, count)),
                       trial=" ".join("-D" + x for x in define.split()))
    return json.loads(out)["rows"]


def both(where, base, mine, *args, define=""):
    """The incumbent and a candidate at the same time on half of the cores each, so that the load is the same for both."""
    count = workers(where) // 2
    with ThreadPoolExecutor(2) as pool:
        x = pool.submit(bench, where, base, *args, count)
        y = pool.submit(bench, where, mine, *args, count, define)
        return x.result(), y.result()


def referee():
    """Prints {file: sha256} of everything that decides a result; run on the machine that simulates."""
    files = sorted(f for p in REFEREE for f in HOME.glob(p))
    print(json.dumps({str(f.relative_to(HOME)): hashlib.sha256(f.read_bytes()).hexdigest() for f in files}))


def check_referee(where):
    frozen = json.loads((ARENA / "REFEREE.json").read_text())
    present = json.loads(where.python("-c", "import lab; lab.referee()"))
    changed = sorted(f for f in frozen.keys() | present.keys() if frozen.get(f) != present.get(f))
    if changed:
        raise SystemExit("the referee is not the one that this run was started with: " + ", ".join(changed))


# ---- comparison -----------------------------------------------------------------------------------------------------------------

key = lambda r: (r["condition"], r["set"], r["clip"], r["seed"])
mean = lambda x: sum(x) / max(len(x), 1)
slowest = lambda rows: sorted(r["ms_max"] for r in rows)[int(.99 * len(rows))]  # the slowest step of 99 % of the runs


def paired(base, new):
    """Change of the loss from base to new: mean and 95 % bootstrap interval over motions, runs rescued, runs lost."""
    before, clips = {key(r): r for r in base}, {}
    for r in new:
        clips.setdefault(r["clip"], []).append(r["loss"] - before[key(r)]["loss"])
    change, rng = [mean(v) for v in clips.values()], random.Random(0)
    boot = sorted(mean(rng.choices(change, k=len(change))) for _ in range(2000))
    rescued = sum(r["success"] and not before[key(r)]["success"] for r in new)
    lost = sum(before[key(r)]["success"] and not r["success"] for r in new)
    return mean(change), boot[50], boot[1949], rescued, lost


def judge(base, new, quiet_ms, limits):
    """The gate's decision. Computing time depends on the load of the computer, so it is judged against the incumbent in the same gate:
    quiet_ms is what a step of the incumbent takes on a quiet machine, and the candidate's time follows from the ratio of the two."""
    d, lo, hi, *_ = paired(base, new)
    gained = sum(r["success"] for r in new) - sum(r["success"] for r in base)
    pace = mean([r["ms50"] for r in new]) / mean([r["ms50"] for r in base])
    slow, slow0 = slowest(new), slowest(base)
    faults = sum(r["faults"] for r in new) - sum(r["faults"] for r in base)
    won = (hi < 0 and gained >= -limits["lost_share"] * len(base) and quiet_ms * pace < limits["step_ms"]
           and slow < max(limits["slow_ms"], limits["slow_ratio"] * slow0) and faults <= limits["faults"])
    return dict(loss=round(d, 5), ci=[round(lo, 5), round(hi, 5)], successes=gained, runs=len(base), promoted=won, pace=round(pace, 3),
                quiet_ms=round(quiet_ms * pace, 2), slow=round(slow, 1), faults=faults)


def summary(rows):
    out = {}
    for c in dict.fromkeys(r["condition"] for r in rows):
        q = [r for r in rows if r["condition"] == c]
        ok = [r for r in q if r["success"]]
        out[c] = dict(success=len(ok), of=len(q), loss=round(mean([r["loss"] for r in q]), 4), **{k: round(mean([r[k] for r in ok]), 2) for k in SHOW})
    return out


def table(rows, name):
    for cond in sorted({r["condition"] for r in rows}):
        for s in sorted({r["set"] for r in rows}) + ["all"]:
            q = [r for r in rows if r["condition"] == cond and s in (r["set"], "all")]
            ok = [r for r in q if r["success"]]
            if q:
                print(f"{name:10s} {cond:5s} {s:18s} loss {mean([r['loss'] for r in q]):.4f}  success {len(ok):4d}/{len(q):<4d}",
                      *(f"{k.replace('_cm', '').replace('_deg', '')} {mean([r[k] for r in ok]):5.1f}" for k in SHOW),
                      f" fell {sum(r['fail'] == 'fell' for r in q)} away {sum(r['fail'] == 'away' for r in q)}",
                      f"ms {mean([r['ms50'] for r in q]):.2f} max {max(r['ms_max'] for r in q):.1f} faults {sum(r['faults'] for r in q)}")


# ---- records --------------------------------------------------------------------------------------------------------------------

@contextlib.contextmanager
def lock(name):
    with open(ARENA / f"{name}.lock", "w") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        yield


def step(folder=None):
    """What is known about a program of the learning: number of the step, session, note, hash, attempts to beat it, time of a step."""
    return json.loads(((folder or ARENA / "incumbent") / "STEP.json").read_text())


def step_folder(n):
    return ARENA / f"steps/step_{n:03d}"


def origin(folder):
    """`step` of a folder to start from. The release controller/ names its learning step in the file VERSION; any other program has none."""
    if (folder / "STEP.json").exists():
        return step(folder)
    if (folder / "VERSION").exists():
        return step(HOME / f"learning/steps/step_{int((folder / 'VERSION').read_text().split()[-1]):03d}")
    return {}


def append(file, row):
    with open(file, "a") as f:
        f.write(json.dumps(row, ensure_ascii=False) + "\n")


def store(source, target, info):
    target.mkdir(parents=True, exist_ok=True)
    for f in FILES:
        if Path(source) != target:
            shutil.copy(Path(source) / f, target / f)
    (target / "STEP.json").write_text(json.dumps(info))


# ---- commands -------------------------------------------------------------------------------------------------------------------

def cmd_init(a):
    if ARENA.exists():
        raise SystemExit(f"{LAB} holds a run already; set LAB_DIR or move it away")
    for folder in (ARENA, SESSIONS, SHARED):
        folder.mkdir(parents=True)
    shutil.copy(a.gate, ARENA / "gate.json")
    known = origin(a.start)
    info = dict(n=known.get("n", 0), session="start", note=known.get("note", str(a.start)), hash=digest(a.start), tries=0,
                quiet_ms=known.get("quiet_ms", json.loads(a.gate.read_text())["limits"]["start_ms"]))
    for folder in (step_folder(info["n"]), ARENA / "incumbent"):
        store(a.start, folder, info)
    (ARENA / "REFEREE.json").write_text(machine(gate=True).python("-c", "import lab; lab.referee()"))
    (SHARED / "EXPERIENCE.jsonl").touch()
    (SHARED / "SKILL_LIBRARY.json").write_text("{}")
    print(f"{LAB}: incumbent is step {info['n']}, from {a.start}. Next: lab.py new s1, lab.py prompt s1")


def cmd_new(a):
    w = SESSIONS / a.name / "work"
    if w.exists():
        w.rename(w.with_name(f"work.{int(time.time())}"))
    with lock("arena"):
        store(ARENA / "incumbent", w, step())
    print(w, "from the incumbent, step", step()["n"])


def cmd_prompt(a):
    focus = json.loads((HOME / "learning/focus.json").read_text()).get(a.name, {})
    text = (HOME / "learning/session_prompt.md").read_text().split("\n---\n", 1)[1]
    fill = dict(NAME=a.name, HOME=HOME, WORK=SESSIONS / a.name / "work", SHARED=SHARED, LAB=f"{sys.executable} {HOME / 'lab.py'}", HOURS=a.hours,
                SETS=focus.get("sets", "bonesrand:1-60"), FOCUS=focus.get("focus", "the largest cluster of failures that no lesson covers yet"))
    print(re.sub(r"\{([A-Z]+)\}", lambda m: str(fill[m[1]]), text).strip())


def cmd_eval(a):
    where = machine()
    x, y = both(where, where.ship(ARENA / "incumbent"), where.ship(a.dir), a.on, a.seeds, a.conditions, define=a.define)
    table(x, "incumbent")
    table(y, "yours")
    d, lo, hi, rescued, lost = paired(x, y)
    print(f"paired change of the loss {d:+.4f} [{lo:+.4f}, {hi:+.4f}]  (negative is better), runs rescued {rescued}, lost {lost}")
    before = {key(r): r["loss"] for r in x}
    for r in sorted(y, key=lambda r: before[key(r)] - r["loss"])[:a.list]:
        print(f"  worse {r['loss'] - before[key(r)]:+.3f} {r['set']} {r['clip']} s{r['seed']} {r['condition']} {r['fail'] or ''}@{r['steps']}"
              f"  xy {r['root_xy_cm']:.0f} ee {r['ee_global_cm']:.0f}")
    for r in [r for r in y if not r["success"]][:a.list]:
        print(f"  fails {r['set']} {r['clip']} s{r['seed']} {r['condition']} {r['fail']} at {r['steps']}/{r['planned']} xy {r['root_xy_cm']:.0f} cm")


def cmd_trace(a):
    where = machine()
    print(where.python("-m", "gtrack.trace", f"program:{where.ship(a.dir)}", a.motion, "--seed", str(a.seed), "--condition", a.conditions))


def cmd_tune(a):
    where = machine()
    print(where.python("-m", "gtrack.tune", where.ship(a.dir), "--params", a.params, "--on", a.on, "--seeds", a.seeds, "--conditions", a.conditions, "--generations",
                       str(a.generations), "--population", str(a.population), "--workers", str(workers(where)), "--define", a.define))


def cmd_rebase(a):
    n = step(a.dir)["n"]
    with lock("arena"):
        now, conflicts = step(), 0
        for f in FILES:
            r = subprocess.run(["git", "merge-file", "-L", "yours", "-L", f"base step {n}", "-L", f"incumbent step {now['n']}", a.dir / f,
                                step_folder(n) / f, ARENA / "incumbent" / f])
            if r.returncode < 0 or r.returncode > 127:
                raise SystemExit(f"git merge-file failed on {f}")
            conflicts += r.returncode
        (a.dir / "STEP.json").write_text(json.dumps(now))
    print(f"merged step {n} -> step {now['n']},", f"{conflicts} conflicts to resolve by hand (look for <<<<<<<)" if conflicts else "no conflicts")


def cmd_promote(a):
    rules = json.loads((ARENA / "gate.json").read_text())
    size = sum((a.dir / f).stat().st_size for f in FILES) / 1000
    if size > rules["limits"]["source_kb"]:
        raise SystemExit(f"{size:.0f} KB of source, at most {rules['limits']['source_kb']}")
    if any(b"<<<<<<<" in (a.dir / f).read_bytes() for f in FILES):
        raise SystemExit("unresolved merge conflict")
    with lock("promote"):
        v = step()
        if step(a.dir)["n"] != v["n"]:
            raise SystemExit(f"the incumbent is now step {v['n']}: rebase, test again, then promote")
        if digest(a.dir) == digest(ARENA / "incumbent"):
            raise SystemExit("identical to the incumbent")
        where = machine(gate=True)
        check_referee(where)
        base, mine = where.ship(ARENA / "incumbent"), where.ship(a.dir)
        first, x, y = 1000 + 100 * v["n"] + v["tries"], [], []  # draws and fresh motions that nobody has seen, for every attempt
        for condition, fresh in rules["fresh"].items():
            on = ",".join([rules["fixed"]] + ([f"bonesrand:{first}-{fresh}"] if fresh else []))
            p, q = both(where, base, mine, on, str(first), condition)
            x, y = x + p, y + q
        table(x, "incumbent")
        table(y, "yours")
        row = judge(x, y, v["quiet_ms"], rules["limits"])
        print(f"validation: loss {row['loss']:+.4f} [{row['ci'][0]:+.4f}, {row['ci'][1]:+.4f}], successes {row['successes']:+d} of {row['runs']}, typical step "
              f"{row['pace']:.2f} x the incumbent's = {row['quiet_ms']} ms when quiet, slowest step of 99 % of runs {row['slow']} ms, faults {row['faults']:+d} ->",
              "PROMOTED" if row["promoted"] else "refused (the interval must lie below 0, no net loss of runs beyond 0.5 %, time within its limits)")
        row = dict(time=time.strftime("%F %T"), session=a.session, base=v["n"], note=a.note, **row, kb=round(size, 1), summary=summary(y))
        with lock("arena"):
            if row["promoted"]:
                row["step"] = v["n"] + 1
                new = dict(n=v["n"] + 1, session=a.session, note=a.note, hash=digest(a.dir), tries=0, quiet_ms=row["quiet_ms"])
                for folder in (step_folder(new["n"]), ARENA / "incumbent", a.dir):
                    store(a.dir, folder, new)
            else:
                (ARENA / "incumbent/STEP.json").write_text(json.dumps(dict(v, tries=v["tries"] + 1)))
            append(ARENA / "PROMOTIONS.jsonl", row)


def cmd_lesson(a):
    with lock("shared"):
        f = SHARED / "EXPERIENCE.jsonl"
        name = f"E{len(f.read_text().splitlines()) + 1:03d}"
        append(f, dict(id=name, session=a.session, time=time.strftime("%T"), base=step()["n"], lesson=a.text, evidence=a.evidence))
    print(name)


def cmd_skill(a):
    with lock("shared"):
        f = SHARED / "SKILL_LIBRARY.json"
        skills = json.loads(f.read_text())
        skills[a.name] = dict(session=a.session, when=a.when, how=a.text, step=step()["n"])
        f.write_text(json.dumps(skills, indent=1, ensure_ascii=False))
    print(len(skills), "skills")


def cmd_status(a):
    print("incumbent", step())
    f = ARENA / "PROMOTIONS.jsonl"
    for line in (f.read_text().splitlines() if f.exists() else [])[-25:]:
        r = json.loads(line)
        parts = (f"{c} {s['success']}/{s['of']} xy {s['root_xy_cm']} ee {s['ee_global_cm']}" for c, s in r["summary"].items())
        print(r["time"][11:16], r["session"], f"step {r['step']}" if r["promoted"] else "refused", f"loss {r['loss']:+.4f} [{r['ci'][0]:+.4f},{r['ci'][1]:+.4f}]",
              *parts, r["note"][:110], sep=" | ")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest="cmd", required=True)
    add = lambda name, *args: [q.add_argument(x) if isinstance(x, str) else q.add_argument(x[0], **x[1]) for q in [s.add_parser(name)] for x in args]
    must, folder, number = dict(required=True), ("dir", dict(type=Path)), lambda n: dict(type=int, default=n)
    runs = ("--on", must), ("--seeds", dict(default="0")), ("--conditions", dict(default="train")), ("--define", dict(default=""))
    add("init", ("--start", dict(type=Path, default=HOME / "controller")), ("--gate", dict(type=Path, default=HOME / "learning/gate.json")))
    add("new", "name")
    add("prompt", "name", ("--hours", number(2)))
    add("eval", folder, *runs, ("--list", number(6)))
    add("trace", folder, "motion", ("seed", dict(type=int)), ("--conditions", dict(default="train")))
    add("tune", folder, *runs, ("--params", must), ("--generations", number(5)), ("--population", number(20)))
    add("rebase", folder)
    add("promote", folder, ("--session", must), ("--note", must))
    add("lesson", ("--session", must), ("--text", must), ("--evidence", must))
    add("skill", ("--session", must), ("--name", must), ("--when", must), ("--text", must))
    add("status")
    a = p.parse_args()
    if re.search("test|valid", getattr(a, "on", "") + getattr(a, "motion", "")):
        raise SystemExit("sessions practise on the practice sets only")
    if a.cmd != "init" and not ARENA.exists():
        raise SystemExit(f"no run in {LAB}: start with lab.py init")
    globals()["cmd_" + a.cmd](a)


if __name__ == "__main__":
    main()
