"""The two examples do what their first lines say: a loop without the referee, and motions of other sources with warnings about wrong ones."""
import subprocess
import sys

import numpy as np
import pytest
from conftest import HOME

from cbwbt import plant
from gtrack import convert

sys.path.insert(0, str(HOME / "examples"))


def test_minimal_loop(still_clock):
    import minimal_loop
    base, height, palms = minimal_loop.main()
    assert base < 2 and height < 2 and palms < 2


@pytest.fixture
def motion(example):
    """A lively motion: the example with a turn and a walk added to its pelvis, arms swinging."""
    q, t = example.qpos.copy(), np.arange(501) / 50
    q[:, 0] += .5 * t
    q[:, 3:7] = np.stack([np.cos(.2 * t), 0 * t, 0 * t, np.sin(.2 * t)], 1)
    q[:, 22] += .5 * np.sin(3 * t)
    q[:, 25] += .8
    return q


def test_formats_give_the_same_motion(tmp_path, motion):
    fine = convert.resample(motion, 50)
    np.savez(tmp_path / "a.npz", qpos=motion, fps=50)
    np.savetxt(tmp_path / "lafan.csv", np.concatenate((motion[:, :3], motion[:, [4, 5, 6, 3]], motion[:, 7:]), 1), delimiter=",")
    yaw = np.degrees(2 * np.arctan2(motion[:, 6], motion[:, 3]))
    table = np.concatenate((np.arange(501)[:, None], 100 * motion[:, :3], np.zeros((501, 2)), yaw[:, None], np.degrees(motion[:, 7:])), 1)
    np.savetxt(tmp_path / "bones.csv", table, delimiter=",", header=",".join(["Frame"] + ["x"] * 35), comments="")
    for name, fps in (("a.npz", 50), ("lafan.csv", 30), ("bones.csv", 120)):
        q, usual = convert.read(tmp_path / name)
        assert usual == fps and not [w for w in convert.warnings(q, 50) if "beyond" not in w]
        np.testing.assert_allclose(q, fine, atol=1e-6)
    assert len(convert.resample(motion, 120)) == 209 and len(convert.resample(motion, 30)) == 834


def test_warnings(motion):
    found = lambda q, fps=50: " | ".join(convert.warnings(q, fps))
    assert found(motion) == ""
    assert "w, x, y, z" in found(motion[:, [0, 1, 2, 4, 5, 6, 3, *range(7, 36)]])
    assert "Isaac Lab" in found(np.concatenate((motion[:, :7], motion[:, 7:][:, convert.ISAAC]), 1))
    assert "degrees?" in found(np.concatenate((motion[:, :7], np.degrees(motion[:, 7:])), 1))
    assert "metres" in found(np.concatenate((100 * motion[:, :3], motion[:, 3:]), 1))
    jump = motion.copy()
    jump[250:, 0] += 1
    jump[250:, 10] += 1.5
    assert "pelvis moves" in found(jump) and "left_knee_joint moves" in found(jump)
    bent = motion.copy()
    bent[100:200, 10] = plant.TABLE["joints"][3]["range"][1] + .2
    assert "left_knee_joint goes 11 deg beyond its range" in found(bent)


def test_track_my_motion(tmp_path, motion):
    """The whole way from a file to errors. A picture needs a graphics driver, which a test machine may not have, so the run ends before it."""
    np.savez(tmp_path / "mine.npz", qpos=motion[:101] + np.r_[0, 0, .05, np.zeros(33)], fps=50)
    r = subprocess.run([sys.executable, str(HOME / "examples/track_my_motion.py"), str(tmp_path / "mine.npz"), "--out", str(tmp_path / "out/mine.png")], capture_output=True, text=True)
    assert "moved -4." in r.stdout and "World frame" in r.stdout, r.stdout + r.stderr
    with np.load(tmp_path / "out/mine.npz") as d:
        assert d["qpos"].shape == (101, 36) and abs(d["qpos"][0, :2]).max() == 0
