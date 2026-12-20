import importlib
import json
import math
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from position_limits import equal_positions

from panda_deployment import franky_motion

START = (0.25, 0.125, 0.5)
DELTA_MM = (1, 0, 0)


@pytest.fixture
def cli(monkeypatch):
    scripts = Path(__file__).resolve().parents[1] / "scripts"
    monkeypatch.syspath_prepend(str(scripts))
    return importlib.import_module("panda_cartesian_move")


@pytest.fixture
def first_move(cli):
    return importlib.import_module("panda_first_move")


CONFIG = {
    "workspace_min_base_m": [0, 0, 0],
    "workspace_max_base_m": [1, 1, 1],
    "existing_uniform_torque_threshold_nm": 2,
    "existing_uniform_force_threshold_n": 3,
}


@pytest.fixture
def limits(cli, tmp_path):
    path = tmp_path / "limits.json"
    path.write_text(json.dumps(CONFIG))
    return cli.Limits.load(path, first_move=True)


def state(ms, dx=0, mode="Idle", command_gap=0, *, dy=0, dz=0):
    x, y, z = START
    # Deliberately use a 90 degree rotation so base X is distinct from EE X.
    pose = [0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1, 0, x + dx, y + dy, z + dz, 1]
    command = pose.copy()
    command[12] += command_gap
    return SimpleNamespace(
        O_T_EE=pose, O_T_EE_c=command, O_ddP_EE_c=[0] * 6,
        joint_contact=[0] * 7, cartesian_contact=[0] * 6,
        joint_collision=[0] * 7, cartesian_collision=[0] * 6,
        q=[0] * 7, dq=[0] * 7, time=SimpleNamespace(to_msec=lambda: ms),
        robot_mode=SimpleNamespace(name=mode), current_errors=[],
        O_dP_EE_c=[0.1 if mode == "Move" else 0, 0, 0, 0, 0, 0],
    )


class Robot:
    def __init__(self, states, polls):
        self._states = iter(states)
        self._polls = iter(polls)
        self.move = Mock()
        self.stop = Mock()
        self.join_motion = Mock(return_value=True)

    @property
    def state(self):
        return next(self._states)

    def poll_motion(self):
        result = next(self._polls)
        if isinstance(result, BaseException):
            raise result
        return result


@pytest.fixture
def sdk():
    return SimpleNamespace(
        Affine=Mock(return_value="affine"),
        CartesianMotion=Mock(return_value="motion"),
        ReferenceType=SimpleNamespace(Absolute="absolute"),
        RelativeDynamicsFactor=Mock(return_value="dynamics"),
    )


def args_for(tmp_path):
    config = tmp_path / "approved-local.json"
    config.write_text(json.dumps(CONFIG))
    return [
        "--limits", str(config), "--start-base-m", *map(str, START),
        "--delta-mm", *map(str, DELTA_MM),
    ]


def test_cli_default_only_previews_and_execute_needs_confirmation(cli, first_move, tmp_path, monkeypatch, capsys):
    open_robot = Mock(side_effect=AssertionError("attempted FCI access"))
    monkeypatch.setattr(cli, "open_robot", open_robot)
    args = args_for(tmp_path)
    assert first_move.main(args) == 0
    preview = json.loads(capsys.readouterr().out)
    assert preview["execution_disabled"] is True
    assert preview["preview_target_base_m"] == pytest.approx((0.251, 0.125, 0.5))
    assert first_move.main(args + ["--execute", "--log", str(tmp_path / "move.jsonl")]) == 1
    assert not (tmp_path / "move.jsonl").exists()
    open_robot.assert_not_called()


@pytest.mark.parametrize("delta", [(0, 0, 0), (1, 1, 0), (2.01, 0, 0), (math.nan, 0, 0)])
def test_bad_delta_fails_before_open(cli, limits, delta):
    with pytest.raises(ValueError):
        cli.plan(START, delta, limits)


def test_both_segments_must_fit_workspace_and_step_budget(cli, limits):
    with pytest.raises(ValueError, match="workspace"):
        cli.plan((0.9995, 0.125, 0.5), DELTA_MM, limits)
    with pytest.raises(ValueError, match="workspace"):
        cli.plan((0.9988, 0.125, 0.5), DELTA_MM, limits, commanded=(0.9995, 0.125, 0.5))
    with pytest.raises(ValueError, match="workspace"):
        cli.plan((0.0002, 0.125, 0.5), DELTA_MM, limits, commanded=(-0.0002, 0.125, 0.5))
    with pytest.raises(ValueError, match="initial EE gap"):
        cli.plan(START, DELTA_MM, limits, commanded=(0.2511, START[1], START[2]))


def test_legacy_config_keeps_stricter_relevant_limits(cli, tmp_path, limits):
    path = tmp_path / "legacy.json"
    path.write_text(json.dumps(dict(CONFIG, safety=dict(CONFIG, max_speed_m_s=0.004,
                                                         position_limits=equal_positions(0.0015)),
                                    max_acceleration_m_s2=0.05, position_tolerance_m=0.0002)))
    legacy = cli.Limits.load(path, first_move=True)
    assert legacy.max_speed == 0.004
    assert legacy.translation_budget_m == 0.0015
    assert legacy.preview_tolerance == 0.0002
    assert legacy.dynamics_factors[1:] == limits.dynamics_factors[1:]


@pytest.mark.parametrize("nested", [False, True])
def test_approved_dynamics_use_cartesian_sdk_limits_without_changing_first_move(tmp_path, limits, nested):
    profile = {"max_speed_m_s": 0.02, "max_acceleration_m_s2": 0.05, "max_jerk_m_s3": 0.5}
    config = dict(CONFIG, position_limits=equal_positions(0.01))
    if nested:
        config["safety"] = dict(config, approved_dynamics=profile)
    else:
        config["approved_dynamics"] = profile
    path = tmp_path / "limits.json"
    path.write_text(json.dumps(config))

    hardware = franky_motion.Limits.load(path)
    assert hardware.max_speed == 0.02
    assert hardware.translation_budget_m == 0.01
    assert hardware.task_target_speed_m_s / 8 == pytest.approx(0.02 / (math.sqrt(3) * 8))
    assert hardware.dynamics_factors == pytest.approx(tuple(
        value / (base * math.sqrt(3)) for value, base in zip((0.02, 0.05, 0.5), (0.68, 1.6, 416.0))
    ))
    assert franky_motion.Limits.load(path, require_approved_dynamics=True) == hardware
    original = franky_motion.Limits.load(path, first_move=True)
    assert original.dynamics_factors == limits.dynamics_factors
    assert original.max_speed == limits.max_speed
    assert original.translation_budget_m == limits.translation_budget_m


def test_reach_requires_explicit_approved_dynamics_without_changing_legacy_loader(tmp_path):
    path = tmp_path / "limits.json"
    path.write_text(json.dumps(dict(CONFIG, position_limits=equal_positions(0.01))))
    assert franky_motion.Limits.load(path).max_speed == franky_motion.DEFAULT_SPEED_M_S
    with pytest.raises(ValueError, match="Reach execution requires explicit approved_dynamics"):
        franky_motion.Limits.load(path, require_approved_dynamics=True)


@pytest.mark.parametrize("profile", [None, {"max_speed_m_s": 0.02}, {
    "max_speed_m_s": 2, "max_acceleration_m_s2": 0.05, "max_jerk_m_s3": 0.5,
}])
def test_invalid_approved_dynamics_are_rejected(tmp_path, profile):
    path = tmp_path / "limits.json"
    path.write_text(json.dumps(dict(CONFIG, position_limits=equal_positions(0.01), approved_dynamics=profile)))
    with pytest.raises(ValueError, match="approved_dynamics|relative factor range"):
        franky_motion.Limits.load(path)


def test_one_confirmed_move_with_static_gap_and_coarse_landing(cli, first_move, limits, sdk, tmp_path, monkeypatch):
    gap = 0.000605
    robot = Robot([state(100, command_gap=gap), state(150, command_gap=gap)] + [
        state(150 + i * 50, dx=i * 0.00015, mode="Move" if i < 4 else "Idle")
        for i in range(1, 5)
    ], [False] * 3 + [True])
    open_robot = Mock(return_value=(sdk, robot))
    monkeypatch.setattr(cli, "open_robot", open_robot)
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock-address")
    log = tmp_path / "move.jsonl"
    args = args_for(tmp_path) + [
        "--execute", "--confirm-fci-and-collision-settings", "--log", str(log),
    ]
    assert first_move.main(args) == 0
    robot.move.assert_called_once_with("motion", asynchronous=True)
    robot.stop.assert_not_called()
    sdk.Affine.assert_called_once()
    assert sdk.Affine.call_args.kwargs["translation"] == pytest.approx((0.251605, 0.125, 0.5))
    assert sdk.Affine.call_args.kwargs["quaternion"] == pytest.approx((0, 0, math.sqrt(0.5), math.sqrt(0.5)))
    sdk.CartesianMotion.assert_called_once_with(
        "affine", "absolute", relative_dynamics_factor="dynamics", return_when_finished=True,
    )
    sdk.RelativeDynamicsFactor.assert_called_once_with(*limits.dynamics_factors)
    events = [json.loads(row) for row in log.read_text().splitlines()]
    assert [row["event"] for row in events] == ["before", "after", "completed"]
    assert events[0]["initial_ee_gap_mm"] == pytest.approx(0.605)
    assert events[1]["displacement_base_mm"] == pytest.approx((0.6, 0, 0))
    assert events[1]["endpoint_error_mm"] == pytest.approx(1.005)
    assert log.stat().st_mode & 0o777 == 0o600
    assert first_move.main(args) == 1
    open_robot.assert_called_once()
    robot.move.assert_called_once()


@pytest.mark.parametrize("second", [state(100), state(300), state(150, dx=0.001), state(150, mode="Move")])
def test_bad_preflight_never_submits(cli, limits, sdk, second):
    robot = Robot([state(100), second], [])
    with pytest.raises(RuntimeError):
        cli.run_once(sdk, robot, limits, START, DELTA_MM, Mock())
    robot.move.assert_not_called()
    robot.stop.assert_not_called()


@pytest.mark.parametrize("result, motion_state, error, stops", [
    (KeyboardInterrupt(), None, KeyboardInterrupt, 1),
    (RuntimeError("SDK error"), None, RuntimeError, 0),
    (False, state(150), RuntimeError, 1),
    (False, state(200, dx=0.0021), RuntimeError, 1),
])
def test_motion_interrupt_failure_and_stale_state_stop_without_retry(cli, limits, sdk, result, motion_state, error, stops):
    robot = Robot([state(100), state(150), motion_state], [result])
    emit = Mock()
    with pytest.raises(error):
        cli.run_once(sdk, robot, limits, START, DELTA_MM, emit)
    robot.move.assert_called_once()
    assert robot.stop.call_count == robot.join_motion.call_count == stops
    if not stops:
        emit.assert_called_with("sdk_motion_error", error=repr(result))


def test_cli_waits_for_fresh_idle_after_join_without_a_joint_speed_gate(cli, limits, sdk):
    moving = state(200, dx=0.00015, mode="Move")
    idle = state(250, dx=0.0003)
    idle.dq[2] = 0.006
    robot = Robot([state(100), state(150), moving, idle], [True])
    cli.run_once(sdk, robot, limits, START, DELTA_MM, Mock())
    robot.move.assert_called_once()
    robot.stop.assert_not_called()


def test_cli_reports_idle_confirmation_timeout_after_join(cli, limits, sdk, monkeypatch):
    clock = iter((0.0, 0.02, 0.06))
    monkeypatch.setattr(cli, "time", SimpleNamespace(monotonic=lambda: next(clock), sleep=lambda _: None))
    robot = Robot([state(100), state(150), state(200, mode="Move")], [True])
    with pytest.raises(RuntimeError, match="Idle confirmation timed out"):
        cli.run_once(sdk, robot, replace(limits, timeout=0.05), START, DELTA_MM, Mock())
    robot.stop.assert_not_called()


@pytest.mark.parametrize("message, expected_preempt", [
    ("libfranka: Move command preempted!", True),
    ("libfranka: Move command aborted: motion aborted by reflex!", False),
])
def test_stopmove_preserves_unexpected_join_errors(message, expected_preempt):
    class ControlException(RuntimeError):
        pass

    error = ControlException(message)
    robot = Robot([], [])
    robot.join_motion.side_effect = error
    emit = Mock()
    assert franky_motion.stop_motion(robot, emit, sdk=SimpleNamespace(ControlException=ControlException)) == (
        True, None if expected_preempt else error,
    )
    robot.stop.assert_called_once()
    emit.assert_called_with("stop_attempt", attempt=1, stop_error=None, joined=True,
                            join_error=repr(error), preempted=expected_preempt)


def test_timeout_stops_and_does_not_repeat_translation(cli, limits, sdk):
    robot = Robot([state(100), state(150)], [False])
    with pytest.raises(RuntimeError, match="timed out"):
        cli.run_once(sdk, robot, replace(limits, timeout=0.001), START, DELTA_MM, Mock())
    robot.move.assert_called_once()
    robot.stop.assert_called_once()


def test_sdk_gate_and_exact_existing_collision_settings(cli, limits, monkeypatch):
    construct = Mock()
    check = Mock(return_value={"matches_target_python_abi_and_versions": False})
    monkeypatch.setattr(franky_motion, "check_sdk", check)
    monkeypatch.setitem(sys.modules, "franky", SimpleNamespace(
        Robot=construct, RealtimeConfig=SimpleNamespace(Enforce="enforce"),
    ))
    with pytest.raises(RuntimeError, match="libfranka 0.9.2"):
        cli.open_robot(limits, "mock-address")
    construct.assert_not_called()
    check.return_value = {"matches_target_python_abi_and_versions": True}
    cli.open_robot(limits, "mock-address")
    construct.assert_called_once_with(
        "mock-address",
        default_torque_threshold=limits.torque_threshold,
        default_force_threshold=limits.force_threshold,
        realtime_config="enforce",
    )


@pytest.mark.parametrize("measured_dx", [0, -0.00015])
def test_sdk_completion_requires_measurable_progress_in_requested_direction(cli, limits, sdk, measured_dx):
    robot = Robot([state(100), state(150), state(200, dx=measured_dx)], [True])
    emit = Mock()
    with pytest.raises(RuntimeError, match="requested direction"):
        cli.run_once(sdk, robot, limits, START, DELTA_MM, emit)
    robot.move.assert_called_once()
    robot.stop.assert_not_called()
    assert [call.args[0] for call in emit.call_args_list] == ["before", "after"]


def test_stop_can_retry_without_resubmitting_even_if_log_fails(cli, limits, sdk):
    robot = Robot([state(100), state(150)], [KeyboardInterrupt()])
    robot.join_motion.side_effect = [False, True]

    def emit(event, **fields):
        if event == "stop_attempt":
            raise OSError("test log no longer writable")

    with pytest.raises(KeyboardInterrupt):
        cli.run_once(sdk, robot, limits, START, DELTA_MM, emit)
    robot.move.assert_called_once()
    assert robot.stop.call_count == robot.join_motion.call_count == 2


@pytest.mark.parametrize("field, value", [
    ("O_T_EE_c", state(150, command_gap=0.0011).O_T_EE_c),
    ("O_dP_EE_c", [0.001, 0, 0, 0, 0, 0]),
    ("O_ddP_EE_c", [0.001, 0, 0, 0, 0, 0]),
    ("O_T_EE_c", None),
])
def test_invalid_commanded_start_aborts_before_move(cli, limits, sdk, field, value):
    before = state(150)
    setattr(before, field, value)
    robot = Robot([state(100), before], [])
    with pytest.raises((ValueError, RuntimeError), match="step limit|planner start|O_T_EE_c"):
        cli.run_once(sdk, robot, limits, START, DELTA_MM, Mock())
    robot.move.assert_not_called()
    robot.stop.assert_not_called()


def test_contact_aborts_an_active_move(cli, limits, sdk):
    sample = state(200, mode="Move")
    sample.cartesian_contact[0] = 1
    robot = Robot([state(100), state(150), sample], [False])
    with pytest.raises(RuntimeError, match="cartesian_contact"):
        cli.run_once(sdk, robot, limits, START, DELTA_MM, Mock())
    robot.move.assert_called_once()
    robot.stop.assert_called_once()


def test_measured_step_limit_stops_even_at_low_speed(cli, limits, sdk):
    states = [state(100), state(150)] + [
        state(150 + i * 100, dx=dx, mode="Move")
        for i, dx in enumerate((0.0004, 0.0008, 0.0012, 0.0016, 0.00205), start=1)
    ]
    robot = Robot(states, [False] * 5)
    with pytest.raises(RuntimeError, match="measured EE displacement"):
        cli.run_once(sdk, robot, limits, START, DELTA_MM, Mock())
    robot.move.assert_called_once()
    robot.stop.assert_called_once()


def manual_args(tmp_path, delta, budget=0.05, **config):
    path = tmp_path / "manual.json"
    values = dict(CONFIG, **config)
    if budget is not None:
        values["position_limits"] = equal_positions(budget)
    path.write_text(json.dumps(values))
    return [
        "--limits", str(path), "--start-base-m", *map(str, START),
        "--delta-mm", *map(str, delta),
    ]


@pytest.mark.parametrize("delta, target", [
    ((0, 0, 40), (0.25, 0.125, 0.54)),
    ((-12, 16, 0), (0.238, 0.141, 0.5)),
])
def test_manual_cli_previews_a_base_vector_without_connection(cli, tmp_path, monkeypatch, capsys, delta, target):
    connect = Mock(side_effect=AssertionError("attempted FCI access"))
    monkeypatch.setattr(cli, "open_robot", connect)
    assert cli.main(manual_args(tmp_path, delta)) == 0
    preview = json.loads(capsys.readouterr().out)
    assert preview["execution_disabled"] is True
    assert preview["preview_target_base_m"] == pytest.approx(target)
    assert cli.main(manual_args(tmp_path, delta) + ["--execute"]) == 1
    connect.assert_not_called()


@pytest.mark.parametrize("delta, budget, workspace_max", [
    ((0, 0, 40), None, [1, 1, 1]),
    ((30, 40, 0), 0.049, [1, 1, 1]),
    ((0, 0, 40), 0.05, [1, 1, 0.53]),
    ((0, 0, 0), 0.05, [1, 1, 1]),
])
def test_manual_cli_requires_approved_distance_and_workspace(cli, tmp_path, monkeypatch, delta, budget, workspace_max):
    connect = Mock(side_effect=AssertionError("attempted FCI access"))
    monkeypatch.setattr(cli, "open_robot", connect)
    assert cli.main(manual_args(tmp_path, delta, budget, workspace_max_base_m=workspace_max)) == 1
    connect.assert_not_called()


@pytest.mark.parametrize("delta", [(0, 0, 40), (1, 0, 1)])
def test_first_move_cannot_use_manual_distance_or_multiple_axes(
    cli, first_move, tmp_path, monkeypatch, delta,
):
    connect = Mock(side_effect=AssertionError("attempted FCI access"))
    monkeypatch.setattr(cli, "open_robot", connect)
    assert first_move.main(manual_args(tmp_path, delta)) == 1
    connect.assert_not_called()


@pytest.mark.parametrize("travel_fraction", [1.0, 0.5])
def test_manual_move_uses_shared_sdk_path_and_verifies_displacement(
    cli, sdk, tmp_path, monkeypatch, travel_fraction,
):
    monkeypatch.setattr(cli, "POLL_S", 0)
    requested = (0, 24, 32)
    actual = tuple(value * travel_fraction for value in requested)
    states = [state(100), state(150)] + [
        state(150 + i * 100, dy=actual[1] * i / 100_000, dz=actual[2] * i / 100_000,
              mode="Move" if i < 100 else "Idle")
        for i in range(1, 101)
    ]
    robot = Robot(states, [False] * 99 + [True])
    connect = Mock(return_value=(sdk, robot))
    monkeypatch.setattr(cli, "open_robot", connect)
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock-address")
    log = tmp_path / "manual-move.jsonl"
    args = manual_args(tmp_path, requested) + ["--execute", "--confirm-fci-and-collision-settings", "--log", str(log)]
    assert cli.main(args) == (0 if travel_fraction == 1 else 1)
    connect.assert_called_once()
    assert connect.call_args.args[0].timeout == 60
    robot.move.assert_called_once_with("motion", asynchronous=True)
    robot.stop.assert_not_called()
    assert sdk.Affine.call_args.kwargs["translation"] == pytest.approx((0.25, 0.149, 0.532))
    assert sdk.Affine.call_args.kwargs["quaternion"] == pytest.approx((0, 0, math.sqrt(0.5), math.sqrt(0.5)))
    assert sdk.CartesianMotion.call_args.args[1] == "absolute"
    events = [json.loads(row) for row in log.read_text().splitlines()]
    assert events[1]["displacement_base_mm"] == pytest.approx(actual)
    assert events[-1]["event"] == ("completed" if travel_fraction == 1 else "failed")


def test_manual_move_stops_on_measured_workspace_exit(cli, sdk, tmp_path, monkeypatch):
    args = manual_args(tmp_path, (0, 0, 40), workspace_max_base_m=[1, 0.1251, 1])
    limits = cli.Limits.load(Path(args[1]))
    robot = Robot([state(100), state(150), state(250, dy=0.0002, mode="Move")], [False])
    monkeypatch.setattr(cli, "POLL_S", 0)
    with pytest.raises(RuntimeError, match="actual EE is outside"):
        cli.run_once(sdk, robot, limits, START, (0, 0, 40), Mock())
    robot.move.assert_called_once()
    robot.stop.assert_called_once()
