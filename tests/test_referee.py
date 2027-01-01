"""The referee repeats itself bit by bit, its inputs mean what they say, and the score is the one that is documented."""
import numpy as np
import pytest

from cbwbt import plant
from gtrack import bench, clips, contract as C, episode, odometry, randomize


def same(a, b):
    return all(repr(a[k]) == repr(b[k]) for k in a if not k.startswith("ms"))


@pytest.mark.parametrize("condition", ["train", "hard", "push"])
def test_same_seed_same_row(controller, model, example, condition):
    first, again, other = (episode.run(controller, model, example, "example_g1.npz", s, condition, max_steps=150) for s in (3, 3, 4))
    assert same(first, again) and not same(first, other)


def test_draws_do_not_change_the_nominal_robot(model, example):
    mass, gain = model.body_mass.copy(), model.actuator_gainprm.copy()
    r = randomize.draw(model, example, "train", episode.stream("x", 0))
    assert (model.body_mass == mass).all() and (model.actuator_gainprm == gain).all() and not np.allclose(r.model.body_mass, mass)
    assert r.pushes and 0 <= r.latency <= 4 and np.abs(r.bias).max() <= .01


def test_strong_shoves(model, example):
    """`push` has the draws of `train`, with forces of 20 to 70 N s in place of its shoves."""
    train, push = (randomize.draw(model, example, c, episode.stream("x", 5)) for c in ("train", "push"))
    assert (train.model.body_mass == push.model.body_mass).all() and train.pushes and not push.pushes and not train.forces
    for first, last, _, force in push.forces:
        assert 20 <= last - first <= 40 and 20 <= np.linalg.norm(force) * (last - first) * .005 <= 70


def test_anchor_holds_the_measured_base(example):
    """The program can rebuild the measured pelvis from the global delta; a robot on the reference has a zero delta."""
    rng = np.random.default_rng(0)
    at = 100 + C.ANCHOR_STEPS
    ref_p, ref_q = example.qpos[at, :3], example.qpos[at, 3:7]
    for _ in range(20):
        turn = rng.uniform(-1, 1)
        p, q = ref_p[0] + rng.normal(size=3) * .2, C.mul(np.array([np.cos(turn / 2), 0, 0, np.sin(turn / 2)]), ref_q[0])
        a = C.anchor(p, q, ref_p, ref_q)
        assert a.shape == (55,)
        np.testing.assert_allclose(C.measured_base(a, ref_p[0], ref_q[0]), [*p, C.yaw(q)], atol=1e-12)
    a = C.anchor(ref_p[0], ref_q[0], ref_p, ref_q)
    np.testing.assert_allclose(a[[0, 5, 6, 7, 8]], [0, 0, 0, 0, 1], atol=1e-12)


def test_ee_delta_ignores_where_the_robot_stands(example):
    slots = [0, *C.WRISTS]
    p, q = example.pos[50][slots], example.quat[50][slots]
    shifted = C.ee_delta(p + [3., -2., 1.], q, p, q)
    np.testing.assert_allclose(shifted, [0] * 6 + [1, 0, 0, 1, 0, 0] * 2, atol=1e-9)
    hand = p + [[0, 0, 0], [.1, 0, 0], [0, 0, 0]]
    assert np.linalg.norm(C.ee_delta(hand, q, p, q)[:3]) == pytest.approx(.1)


def test_odometry_is_held_between_corrections():
    still = odometry.Noise(walk_xy=0, walk_z=0, walk_yaw=0, white=(0, 0))
    sensor = odometry.Odometry(still, np.random.default_rng(1))
    path = np.array([sensor.read(np.zeros(3), np.array([1., 0, 0, 0]))[0] for _ in range(500)])
    jumps = (np.abs(np.diff(path, axis=0)).max(1) > 0).sum()
    assert 95 <= jumps <= 110  # 10.3 Hz over 10 s


def test_loss():
    zero = {k: 0. for k in "ee_global_cm root_xy_cm body_global_cm yaw_deg ee_rot_deg joint_deg".split()}
    assert bench.loss(dict(zero, success=True)) == 0 and bench.loss(dict(zero, success=False)) == 1
    assert bench.loss(dict(zero, success=True, ee_global_cm=15.)) == pytest.approx(.2)
    assert bench.loss(dict({k: 1e9 for k in zero}, success=True)) == pytest.approx(1)


def test_motion_formats(tmp_path, model, example):
    """A plain qpos file, a prepared clip and the example's own format give the same reference."""
    np.savez(tmp_path / "plain.npz", qpos=example.qpos, fps=50)
    clips.save(tmp_path / "clip.npz", example.qpos, model)
    for name in ("plain", "clip"):
        r = clips.load(tmp_path / f"{name}.npz", model)
        np.testing.assert_allclose(r.qpos, example.qpos, atol=1e-12)
        np.testing.assert_allclose(r.pos, example.pos, atol=1e-6)
    np.savez(tmp_path / "slow.npz", qpos=example.qpos, fps=30)
    with pytest.raises(ValueError):
        clips.load(tmp_path / "slow.npz", model)
    assert example.pos.shape == (501, 14, 3) and len(plant.JOINTS) == 29


def test_sets():
    assert bench.spans("0-2,5") == [0, 1, 2, 5]
    assert [s for _, s in bench.clip_list("example,practice_lafan:0-3,bones_s1_hard:7")] == ["example"] + ["practice_lafan"] * 3 + ["bones_s1_hard"]
