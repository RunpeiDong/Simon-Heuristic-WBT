"""The program follows the example motion in the world, reads only what it may, and is the last step of the learning."""
import hashlib
import json

import numpy as np
import pytest
from conftest import HOME

import lab
from cbwbt import plant
from gtrack import episode


@pytest.mark.parametrize("condition, base, palms", [("clean", 2, 2), ("train", 8, 8), ("hard", 12, 12)])
def test_follows_the_example(controller, model, example, condition, base, palms):
    r = episode.run(controller, model, example, "example_g1.npz", 0, condition)
    assert r["success"] and r["steps"] == r["planned"] == 500 and r["faults"] == 0
    assert r["root_xy_cm"] < base and r["ee_global_cm"] < palms


def test_reads_only_what_it_is_given(controller, model, example):
    """It works on a packet that holds nothing but sensors, the two deltas and its own past targets, and sends one target per joint."""
    seen = []

    class Spy:
        reset = controller.reset

        def act(self, obs, preview):
            seen.append((set(vars(obs)), len(preview), controller.act(obs, preview)))
            return seen[-1][2]
    episode.run(Spy(), model, example, "example_g1.npz", 0, "train", max_steps=20)
    for names, ahead, target in seen:
        assert names == {"step", "issued", "gyro", "accel", "quat", "joint_pos", "joint_vel", "anchor", "ee", "ee_hist"}
        assert ahead <= 51 and target.shape == (len(plant.JOINTS),) and np.isfinite(target).all()


def test_steps_of_the_learning_are_complete():
    """Every intermediate program has its sources, and the release is the last of them."""
    release, learned = (HOME / "controller/VERSION").read_text().splitlines()
    assert release == "v1.0"
    last, steps = int(learned.split()[-1]), HOME / "learning/steps"
    folders = sorted(steps.glob("step_*"))
    assert [f.name for f in folders] == [f"step_{i:03d}" for i in range(last + 1)]
    for f in folders[1:]:
        gate = lab.step(f)["gate"]
        assert lab.digest(f) == lab.step(f)["hash"] and (gate["ci"][1] < 0 or "decision" in gate)
    assert lab.digest(folders[-1]) == lab.digest(HOME / "controller")
    limit = json.loads((HOME / "learning/gate.json").read_text())["limits"]["source_kb"]
    assert sum((HOME / "controller" / f).stat().st_size for f in lab.FILES) <= 1000 * limit
    decisions = [json.loads(line) for line in (steps / "PROMOTIONS.jsonl").read_text().splitlines()]
    assert [r["step"] for r in decisions if r["promoted"]] == list(range(1, last + 1))


def test_example_is_the_published_one():
    """The motion of the repository of Xie, Wang, & Yue (MIT), unchanged."""
    assert hashlib.sha256((HOME / "examples/example_g1.npz").read_bytes()).hexdigest().startswith("7723569a45137837")
