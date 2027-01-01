"""The lab on one computer: the gate's decision, a whole round of a session, and the same over ssh (with a stand-in for ssh)."""
import json
import os
import subprocess
import sys

import pytest
from conftest import HOME

import lab

LIMITS = json.loads((HOME / "learning/gate.json").read_text())["limits"]


def rows(losses, ms=2., slow=8., faults=0):
    return [dict(condition="train", set="s", clip=f"c{i}", seed=0, loss=x, success=x < 1, fail=None, ms50=ms, ms_max=slow, faults=faults) for i, x in enumerate(losses)]


BASE = [.2, .3, .25, .4, .35, .3, .2, .45] * 50


@pytest.mark.parametrize("new, more, won", [
    ([x - .01 for x in BASE], {}, True),                                # better on every motion
    ([x + .01 for x in BASE], {}, False),                               # worse
    ([x + (.1 if i % 2 else -.101) for i, x in enumerate(BASE)], {}, False),  # a gain that could be luck
    ([1.] * 4 + [x - .05 for x in BASE[4:]], {}, False),                # better on the whole, but it loses 1 % of the runs
    ([x - .01 for x in BASE], dict(ms=4.), False),                      # twice as slow: beyond the limit of a step
    ([x - .01 for x in BASE], dict(slow=40.), False),                   # single steps that are too slow
    ([x - .01 for x in BASE], dict(faults=1), False)])                  # failures of the planner
def test_gate_decision(new, more, won):
    assert lab.judge(rows(BASE), rows(new, **more), 2.9, LIMITS)["promoted"] is won


def test_pairs_are_compared_not_means():
    """A small gain on every motion is certain although the motions differ far more among each other."""
    base = rows([.1, .9] * 30)
    d, lo, hi, rescued, lost = lab.paired(base, rows([x - .005 for x in [.1, .9] * 30])[::-1])
    assert d == pytest.approx(-.005) and lo == pytest.approx(hi) and (rescued, lost) == (0, 0)


def call(where, *args, ok=True, **env):
    r = subprocess.run([sys.executable, str(HOME / "lab.py"), *map(str, args)], env=dict(os.environ, LAB_DIR=str(where), LAB_WORKERS="2", **env), capture_output=True, text=True)
    assert (r.returncode == 0) is ok, r.stdout + r.stderr
    return r.stdout + r.stderr


def test_a_round(tmp_path):
    where = tmp_path / "lab"
    call(where, "init", "--start", HOME / "learning/steps/step_000", "--gate", HOME / "learning/gate_example.json")
    call(where, "new", "s1")
    call(where, "new", "s2")
    one, two, arena = where / "sessions/s1/work", where / "sessions/s2/work", where / "arena"
    assert "identical" in call(where, "promote", one, "--session", "s1", "--note", "nothing", ok=False)
    assert "practice sets only" in call(where, "eval", one, "--on", "test_lafan", ok=False)
    for f in lab.FILES:
        (one / f).write_bytes((HOME / "controller" / f).read_bytes())
    assert "paired change of the loss -" in call(where, "eval", one, "--on", "example")
    assert "PROMOTED" in call(where, "promote", one, "--session", "s1", "--note", "the release")
    assert lab.step(arena / "incumbent")["n"] == 1 and lab.digest(arena / "steps/step_001") == lab.digest(HOME / "controller")

    (two / "robot.h").write_text((two / "robot.h").read_text() + "// s2\n")  # s2 still builds on step 0
    assert "rebase" in call(where, "promote", two, "--session", "s2", "--note", "a comment", ok=False)
    assert "no conflicts" in call(where, "rebase", two)
    assert (two / "robot.h").read_text().endswith("// s2\n") and (two / "plan.c").read_bytes() == (one / "plan.c").read_bytes()
    assert "refused" in call(where, "promote", two, "--session", "s2", "--note", "a comment")
    decisions = [json.loads(x) for x in (arena / "PROMOTIONS.jsonl").read_text().splitlines()]
    assert [r["promoted"] for r in decisions] == [True, False] and lab.step(arena / "incumbent")["tries"] == 1
    assert decisions[1]["loss"] == 0  # the same program gives the same runs

    frozen = json.loads((arena / "REFEREE.json").read_text())
    frozen["gtrack/bench.py"] = "0" * 64
    (arena / "REFEREE.json").write_text(json.dumps(frozen))
    assert "gtrack/bench.py" in call(where, "promote", two, "--session", "s2", "--note", "another referee", ok=False)

    assert "E001" in call(where, "lesson", "--session", "s1", "--text", "It works.", "--evidence", "1 run")
    call(where, "skill", "--session", "s1", "--name", "look", "--when", "always", "--text", "trace")
    assert json.loads((where / "shared/SKILL_LIBRARY.json").read_text())["look"]["step"] == 1
    prompt = call(where, "prompt", "s1")
    assert str(one) in prompt and "{" not in prompt
    assert "refused" in call(where, "status")


def test_over_ssh(tmp_path):
    """LAB_HOST sends every simulation through `ssh HOST COMMAND`; the stand-in runs the command here, in another clone of the code."""
    (tmp_path / "bin").mkdir()
    (tmp_path / "bin/ssh").write_text('#!/bin/bash\necho "$1" >> "$SSH_LOG"\nshift\nexec bash -c "$*"\n')
    (tmp_path / "bin/ssh").chmod(0o755)
    clone = tmp_path / "clone"
    clone.mkdir()
    for name in ("lab.py", "cbwbt", "gtrack", "robots", "sets", "examples"):
        (clone / name).symlink_to(HOME / name)
    env = dict(LAB_HOST="user@computer", LAB_HOST_DIR=str(clone), LAB_HOST_PYTHON=sys.executable, PATH=f"{tmp_path / 'bin'}:{os.environ['PATH']}", SSH_LOG=str(tmp_path / "log"))
    where = tmp_path / "lab"
    call(where, "init", "--gate", HOME / "learning/gate_example.json", **env)
    call(where, "new", "s1", **env)
    work = where / "sessions/s1/work"
    assert "paired change of the loss +0.0000" in call(where, "eval", work, "--on", "example", **env)
    assert "tilt" in call(where, "trace", work, "example", "0", **env)
    assert set((tmp_path / "log").read_text().split()) == {"user@computer"} and not (where / "cand").exists()
