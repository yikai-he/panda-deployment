"""Small deterministic tests without simulation, local artifacts or hardware."""

import ast
import json
import numpy as np
import pytest
from offline_experiments.policy_supervision import common as io, replay as r
from offline_experiments.policy_supervision.statistics_io import stats, sim_summary


@pytest.fixture
def episode():
    return dict(
        obs=np.zeros((200, 39)),
        next=np.zeros((200, 39)),
        action=np.zeros((200, 4)),
        before=np.zeros((200, 3)),
        after=np.zeros((200, 3)),
        success=np.arange(200) == 2,
        terminated=np.zeros(200, bool),
        truncated=np.arange(200) == 199,
    )


@pytest.mark.parametrize(
    "key,value",
    [
        ("obs", np.zeros((199, 39))),
        ("action", np.zeros((200, 3))),
        ("action", np.full((200, 4), 1.01)),
        ("truncated", np.ones(200, bool)),
        ("terminated", np.ones(200, bool)),
        ("next", np.ones((200, 39))),
    ],
)
def test_contract_and_boundaries(episode, key, value):
    io.check(episode)
    with pytest.raises(AssertionError):
        io.check(dict(episode, **{key: value}))


def test_parity():
    e = io.error([[0.2, 0.1]], np.array([[0.2, 0.2]]))
    assert e["maximum"] == 0.1 and e["mae"] == 0.05 and e["axis_max"] == [0.0, 0.1]


def test_final_observation(tmp_path, episode, monkeypatch):
    monkeypatch.setattr(io, "OUT", tmp_path)
    episode["next"][-1, 0] = 0.42
    m = dict(environment=dict(task="reach"), model_sha256="test", transitions=1)
    io.save("reach", 0, 0, 300, episode, m)
    with np.load(io.dest("reach", 0, 0)) as data:
        io.check(dict(data))
        assert data["next"][-1, 0] == 0.42 and "commanded" not in data
        assert json.loads(str(data["metadata"]))["row"] == 0
    with pytest.raises(FileExistsError):
        io.save("reach", 0, 0, 300, episode, m)


def test_timing_and_phase(episode):
    x = np.zeros((200, 3))
    x[:4, 0] = [1, -1, 0, 1]
    _, labels, rev, axes, cos, k = r.phase("reach", dict(episode, goal=x, xyz=x))
    assert k == 2 and labels[k] != "post_success" and labels[k + 1] == "post_success"
    assert rev.sum() == 1 and axes[1] and np.isnan(cos[3])
    assert (k < r.first(np.arange(200) == 3)) and not (k < r.first(np.arange(200) == 2))
    assert r.first(np.zeros(200, bool)) == 200
    assert stats(r.norm(x))["mean"] == 3 / 200


def test_transforms_and_adapter():
    m = r.positions("push", np.array([[0, 0.6, 0.2]] * 3))
    np.testing.assert_allclose(m[0], [0.44, 0, 0.299])
    a = np.array([[1.0, 0, 0, 0]] * 3)
    t, d, rate, box = r.targets("push", m, a, 20)
    assert rate.sum() == 3 and not box.any()
    np.testing.assert_allclose(r.norm(d), 0.01 / (20 * np.sqrt(3)))
    np.testing.assert_allclose(t[-1], m[0] + 3 * d[0])
    np.testing.assert_allclose(r.accepted_target(t, 1), [t[0]] * 3)
    assert np.isnan(r.accepted_target(t, 0)).all()
    q, step, _, _ = r.targets("reach", m, a, 8)
    np.testing.assert_allclose(step, [[0, -0.1, 0]] * 3)


@pytest.mark.parametrize("workspace", [True, False])
@pytest.mark.parametrize("task", ["reach", "push"])
def test_scalar_and_vector(task, workspace):
    m = np.full((3, 3), 0.5)
    t = m + np.array([[0.009, 0, 0], [0.011, 0, 0], [0.004, 0, 0]])
    c = m[None] - np.array([0.005, 0, 0])
    s = r.shadow(task, m, t, c, workspace)
    assert list(s["issue"][0]) == [0, 4, 0]
    assert s["end"][0] == 1
    assert list(np.arange(3) > s["end"][0]) == [False, False, True]
    assert r.verify_prefix(task, m, t, c, s, workspace)[0] != "none"
    assert r.prior.reach_interval(0.005, 0, 0.02)[1] == pytest.approx(0.010)


def test_clock():
    idx, new = r.schedule(200, 8, 20)
    assert len(idx) == 500 and new.sum() == 200 and idx[3] == 1
    idx, new = r.schedule(200, 20, 8)
    assert len(idx) == 80 and new.all() and idx[3] == 7


def test_seed_cluster():
    rows = [dict(task="push", seed=s, row=i, success=i == 20) for s in range(5) for i in [0, 20]]
    a = next(sim_summary(rows))
    assert a["recorded"] == 10 and a["mean"] == 0.5 and a["n"] == 2


def test_no_hardware_clients():
    for path in io.HERE.glob("*.py"):
        for node in ast.walk(ast.parse(path.read_text())):
            mods = (
                [node.module]
                if isinstance(node, ast.ImportFrom)
                else [a.name for a in node.names] if isinstance(node, ast.Import) else []
            )
            assert all(
                (m or "").split(".")[0] not in ("franky", "libfranka", "rclpy", "rospy", "pyrealsense2")
                for m in mods
            )


@pytest.mark.parametrize("task", ["reach", "push"])
def test_export_against_native_vectors(task):
    if not (io.WORK / io.CFG[task]["artifact"] / "model.npz").exists():
        pytest.skip("local trained artifact absent")
    path, manifest = io.artifact(task)
    with np.load(path / "parity.npz") as reference, np.load(path / "model.npz") as model:
        z = reference["observations"]
        assert z.shape == (64, 39)
        for i in range(3):
            z = z @ model[f"weight{i}"].T + model[f"bias{i}"]
            z = np.maximum(z, 0) if i < 2 else np.tanh(z)
        assert z.shape == (64, 4) and abs(z).max() <= 1
        assert io.error(z, reference["native_actions"])["maximum"] <= manifest["parity"]["tolerance"]


def test_unknown_command_and_stop():
    m = np.full((2, 3), 0.4)
    state = r.shadow("reach", m, m, np.full((1, 2, 3), np.nan), True)
    assert state["end"][0] == 0 and (state["issue"] == -1).all()
