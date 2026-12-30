from types import SimpleNamespace

import numpy as np
import pytest

from panda_deployment.lab_episode import Episode, PadCalibration
from tools.mock_executor import MockExecutor
from panda_deployment.lab_policy import LabPolicy
from panda_deployment.lab_tasks import TASKS, CONTROL


def episode(task):
    return Episode(task, dict(goal_world_m="auto", table_z_base_m=.01),
                   np.eye(4), SimpleNamespace(zero=np.eye(4)) if task == "hammer" else None)


@pytest.mark.parametrize("task", TASKS)
def test_goal_frozen_success_is_not_terminal(task):
    manager = episode(task)
    policy = LabPolicy(task, mock=True)
    obs = np.zeros(39, np.float32)
    obs[4:7] = [.1, .65, .15]
    first = manager.advance(obs, policy)
    goal = obs[36:].copy()
    assert first["episode"]["task_success"] is None
    obs[4:7] = [.2, .5, .25]
    if task == "reach":
        obs[:3] = goal
    elif task == "hammer":
        obs[11:14] = goal
    else:
        obs[4:7] = goal
    next_row = manager.advance(obs, policy)
    np.testing.assert_array_equal(goal, obs[36:])
    assert next_row["episode"]["geometry_reached"]
    assert next_row["episode"]["task_success"] is None
    second = manager.advance(obs, policy)
    assert second["episode"]["success_streak"] == 2 and "preview" in second
    final = manager.advance(obs, policy)
    assert final["episode"]["success_confirmed"] and "preview" in final
    assert final["episode"]["first_success_step"] == 1
    assert manager.terminal is None
    obs[:3] = obs[4:7] = obs[11:14] = [1., 1., 1.]
    if task == "window_open":
        obs[4:7] = manager.goal - .130 * manager.axis  # Fully closed.
    while manager.steps < CONTROL["horizon"]:
        assert "preview" in manager.advance(obs, policy)
    result = manager.advance(obs, policy)
    assert "preview" not in result
    stats = result["episode"]
    assert stats["episode_success"] and not stats["final_success"]
    assert stats["success_steps"] == 3 and stats["observed_steps"] == 200
    assert stats["success_ratio"] == pytest.approx(3/200)
    with pytest.raises(ValueError, match="terminated"):
        manager.advance(obs, policy)


@pytest.mark.parametrize("task", TASKS)
def test_full_horizon_feedback(task):
    manager = episode(task)
    policy = LabPolicy(task, mock=True)
    executor = MockExecutor(task, [.45, 0, .1], .05 if task == "hammer" else 0)
    obs = np.zeros(39, np.float32)
    obs[4:7] = [.1, .6, .1]
    if task == "reach":
        # An unreachable test goal exercises timeout even with ideal following.
        manager.goal = np.array([0., .6, .7])
    for _ in range(CONTROL["horizon"]):
        x, y, z = executor.tcp
        obs[:4] = [-y, x + .16, z, executor.width / .085]
        result = manager.advance(obs, policy)
        executor.step(result["preview"])
        obs[18:36] = obs[:18]
    assert executor.time_ns == 25_000_000_000
    final = manager.advance(obs, policy)
    assert final["episode"]["status"] == "horizon" and "preview" not in final
    assert final["episode"]["task_success"] is False


def test_push_height_and_fault_priority():
    manager = episode("push_cube")
    obs = np.zeros(39, np.float32)
    manager.advance(obs)
    obs[4:7] = obs[36:] + [0, 0, .006]
    result = manager.advance(obs, evidence=dict(axial_contact=True, blocked=False))
    assert not result["episode"]["geometry_reached"]
    obs[4:7] = obs[36:]
    manager.advance(obs)
    manager.advance(obs)
    final = manager.advance(obs, evidence=dict(blocked=True))
    assert final["episode"]["status"] == "blocked" and not final["episode"]["task_success"]


def test_measured_dynamic_tcp():
    table = PadCalibration([[0, .01, 0, -.07], [.08, .03, 0, -.05]])
    row = dict(gripper_width_m=.04, ee_position_base_m=[.45, .05, .2],
               ee_quaternion_base_xyzw=[0, 0, 2**-.5, 2**-.5])
    np.testing.assert_allclose(table.tcp(row), [.45, .07, .14])
    with pytest.raises(ValueError, match="outside"):
        table.tcp(dict(row, gripper_width_m=.085))
    with pytest.raises(ValueError):
        PadCalibration([[0, 0, 0, 0], [0, 0, 0, 0]])


def test_button_rebound_single_sample_and_legacy_flags():
    manager = Episode("button", dict(goal_world_m="auto", success_frames=1), np.eye(4))
    obs = np.zeros(39, np.float32)
    manager.advance(obs)
    obs[6] = -.014
    assert not manager.advance(obs)["episode"]["geometry_reached"]
    obs[6] = -.015
    result = manager.advance(obs, evidence=dict(valid_drive=False, axial_contact=False))
    assert result["episode"]["episode_success"] and manager.terminal is None


@pytest.mark.parametrize("value", [False, 0, 1.5, 201])
def test_bad_confirmation_length(value):
    with pytest.raises(ValueError, match="success_frames"):
        Episode("button", dict(goal_world_m="auto", success_frames=value), np.eye(4))


def test_hammer_uses_disk_not_hammer_and_resets_on_retraction():
    manager = episode("hammer")
    obs = np.zeros(39, np.float32)
    obs[4] = -.05
    assert not manager.advance(obs)["episode"]["geometry_reached"]
    for x, count in [(-.034, 1), (-.035, 2), (-.033, 0), (-.034, 1)]:
        obs[11] = x
        assert manager.advance(obs)["episode"]["success_streak"] == count


@pytest.mark.parametrize("task", TASKS)
def test_success_only_after_action_200(task):
    manager = episode(task)
    manager.goal = np.zeros(3)
    obs = np.ones(39, dtype=np.float32)
    obs[11] = 1.  # Hammer insertion axis is -X.
    if task == "window_open":
        obs[4:7] = manager.goal - .130 * manager.axis  # Fully closed.
    policy = LabPolicy(task, mock=True)
    obs[3] = 0.
    for _ in range(200):
        assert "preview" in manager.advance(obs, policy)
    final = manager.advance(np.zeros(39, dtype=np.float32), policy)
    stats = final["episode"]
    assert stats["episode_success"] and stats["final_success"]
    assert stats["first_success_step"] == 200 and stats["success_steps"] == 1
    assert not stats["success_confirmed"] and stats["evaluation_complete"]
    assert "preview" not in final


@pytest.mark.parametrize("task,component", [
    ("reach", 0), ("push_cube", 4), ("push_cuboid", 4), ("button", 6),
    ("window_open", 4), ("window_close", 4), ("hammer", 11),
])
def test_task_scores_only_its_observed_position(task, component):
    manager = Episode(task, {"goal_world_m": [0., 0., 0.]}, np.eye(4),
                      SimpleNamespace(zero=np.eye(4)) if task == "hammer" else None)
    obs = np.zeros(39, dtype=np.float32)
    obs[[0, 4, 6, 11]] = 1.
    assert manager.evaluate(obs)["geometry_reached"] is False
    if component == 4:
        obs[6] = 0.
    obs[component] = 0.
    assert manager.evaluate(obs)["geometry_reached"] is True


@pytest.mark.parametrize("task", TASKS)
def test_fixed_goal_does_not_depend_on_automatic_setup(task):
    goal = [.22, .43, .14]
    manager = Episode(task, {"goal_world_m": goal}, np.eye(4))
    for point in (np.zeros(3), np.ones(3)):
        manager.freeze_goal(point)
        np.testing.assert_array_equal(manager.goal, goal)


def test_hammer_must_not_freeze_goal_from_body_before_nail_zero():
    manager = Episode("hammer", {"goal_world_m": "auto"}, np.eye(4), SimpleNamespace(zero=None))
    with pytest.raises(ValueError, match="frozen unloaded disk"):
        manager.freeze_goal(np.ones(3))
    assert manager.goal is None
