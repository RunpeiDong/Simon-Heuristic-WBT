"""Preparation of motions: resampling, the rule for what a G1 can follow, and lists that do not overlap."""
import hashlib
import json
import re
import subprocess
import sys

import numpy as np
from conftest import HOME

from gtrack import convert, prepare


def test_lafan_file_becomes_50_hz(tmp_path):
    t = np.arange(91) / 30  # 3 s: x = t, a steady turn of 0.5 rad/s about z, joint 0 = 0.1 t
    x = np.zeros((91, 36))
    x[:, 0], x[:, 2], x[:, 5], x[:, 6], x[:, 7] = t, .79, np.sin(.25 * t), np.cos(.25 * t), .1 * t
    np.savetxt(tmp_path / "walk1_subject1.csv", x, delimiter=",")
    q = prepare.read_lafan(tmp_path / "walk1_subject1.csv")
    s = np.arange(151) / 50
    assert q.shape == (151, 36)
    np.testing.assert_allclose(q[:, 0], s, atol=1e-9)
    np.testing.assert_allclose(q[:, 3:7], np.stack([np.cos(.25 * s), 0 * s, 0 * s, np.sin(.25 * s)], 1), atol=1e-9)
    np.testing.assert_allclose(q[:, 7], .1 * s, atol=1e-9)
    assert len(prepare.source("walk1_subject1_f000030", tmp_path)) == 101


def test_broken_last_frame_is_found_and_held(example):
    q = example.qpos.copy()
    assert convert.broken_end(q, 50) is None and np.array_equal(convert.hold_end(q, 50), q)
    for column, step in ((0, .8), (12, 1.5)):  # the pelvis, a joint
        bad = q.copy()
        bad[-2:, column] += step
        good = len(q) - 3
        assert convert.broken_end(bad, 50) == good and any("jump" in w for w in convert.warnings(bad, 50))
        held = convert.hold_end(bad, 50)
        assert len(held) == len(q) and np.array_equal(held[:good + 1], q[:good + 1]) and (held[good:] == q[good]).all() and convert.broken_end(held, 50) is None
    bad = q.copy()
    bad[40:, 0] += .8  # in the middle it is only reported
    assert convert.broken_end(bad, 50) is None and np.array_equal(convert.hold_end(bad, 50), bad) and any("jump" in w for w in convert.warnings(bad, 50))


def test_copy_of_the_leaderboards_motions_without_broken_ends(tmp_path, example):
    a, good, bad = tmp_path / "a", np.repeat(example.qpos[:60], 2, 0), None
    for split in ("locomotion", "manipulation", "ground", "dance"):
        (a / split).mkdir(parents=True)
        bad = good.copy()
        bad[-1, 0] += 5
        for name, q in (("fine.npz", good), ("broken.npz", bad)):
            np.savez(a / split / name, qpos=q, other=np.arange(3))
        sums = {n: hashlib.sha256((a / split / n).read_bytes()).hexdigest() for n in ("fine.npz", "broken.npz")}
        (a / split / "checksums.json").write_text(json.dumps(sums))
        (a / split / "motion-list.txt").write_text("fine.npz\nbroken.npz\n")
    run = lambda: subprocess.run([sys.executable, str(HOME / "leaderboard/repair_dataset.py"), str(a), str(tmp_path / "b")], capture_output=True, text=True)
    r = run()
    assert r.returncode == 0 and r.stdout.count("1 files repaired") == 4, r.stdout + r.stderr
    for split in ("locomotion", "dance"):
        b = tmp_path / "b" / split
        assert (b / "fine.npz").read_bytes() == (a / split / "fine.npz").read_bytes()
        with np.load(b / "broken.npz") as d:
            assert np.array_equal(d["qpos"][:-1], good[:-1]) and np.array_equal(d["qpos"][-1], good[-2]) and np.array_equal(d["other"], np.arange(3))
        assert json.loads((b / "checksums.json").read_text())["broken.npz"] == hashlib.sha256((b / "broken.npz").read_bytes()).hexdigest()
    assert run().returncode != 0  # never over an existing folder


def test_rule_for_motions(model, example):
    q = example.qpos.copy()
    q[:, :3] += [2, 1, .05]
    good, why = prepare.fit(q, model)
    assert why == "ok" and abs(good[0, :2]).max() == 0 and abs(np.quantile(prepare.lowest(good, model), .02)) < 1e-9
    assert prepare.fit(q[:60], model)[1] == "short"
    assert prepare.fit(q + np.r_[0, 0, .2, np.zeros(33)], model)[1] == "height"
    fast = q.copy()
    fast[np.arange(len(fast)) % 4 < 2, 7] += 1.6
    assert prepare.fit(fast, model)[1] == "speed"
    wide = q.copy()
    wide[:, 10] = 4
    assert prepare.fit(wide, model)[1] == "range"


def test_new_split_keeps_kinds_apart():
    names = [f"{verb}_{i}_{side}_{take:03d}__A{100 + take}{mirror}" for verb in ("walk", "crawl", "sit_on_chair") for i in range(1200) for side in "RL"
             for take in (1, 2) for mirror in ("", "_M")]
    sets = prepare.draw(names, ["run1_subject5", *(f"walk{i}_subject1" for i in range(12))], 0)
    kind = lambda n: re.sub(r"(_[RL])?(_\d+)?__A\d+(_M)?$", "", n)
    for group in ("floor", "everyday"):
        kinds = [{kind(n) for n in sets[f"{part}_{group}"]} for part in ("test", "valid", "practice")]
        assert all(kinds) and not (kinds[0] & kinds[1] or kinds[0] & kinds[2] or kinds[1] & kinds[2])
    assert not any("chair" in n for s in sets.values() for n in s)
    assert {n.split("_f")[0] for n in sets["test_lafan"]} == {"run1_subject5"}


def test_lists_of_the_run():
    read = lambda name: set((HOME / "sets" / f"{name}.txt").read_text().split())
    for name, count in prepare.QUOTA.items():
        assert len(read(name)) == count, name
    for group in ("lafan", "everyday", "floor"):
        test, valid, practice = (read(f"{part}_{group}") for part in ("test", "valid", "practice"))
        assert not (test & valid or test & practice or valid & practice)
    assert all("subject5" in n for n in read("test_lafan"))
    assert not any("subject5" in n for part in ("valid", "practice") for n in read(f"{part}_lafan"))
