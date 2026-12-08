import importlib.util
import json
import math
import sys
from dataclasses import asdict, replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from panda_deployment.panda_controller import SafetyLimits

START = (0.25, 0.125, 0.5)
DELTA_MM = (1, 0, 0)


@pytest.fixture
def cli():
    path = Path(__file__).resolve().parents[1] / "scripts" / "panda_first_move.py"
    spec = importlib.util.spec_from_file_location("panda_first_move", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def limits(cli):
    return cli.CommissioningLimits(
        SafetyLimits((0, 0, 0), (1, 1, 1), 0.002, 0.010, 0.003,
                     100_000_000, 100_000_000, 100_000_000),
        max_acceleration_m_s2=0.05, max_jerk_m_s3=0.5, motion_timeout_s=1,
        position_tolerance_m=0.00025,
        existing_uniform_torque_threshold_nm=2, existing_uniform_force_threshold_n=3,
    )


def state(ms, dx=0, mode="Idle"):
    x, y, z = START
    # Deliberately use a 90 degree rotation so base X is distinct from EE X.
    pose = [0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1, 0, x + dx, y, z, 1]
    return SimpleNamespace(
        O_T_EE=pose, O_T_EE_c=pose.copy(), O_ddP_EE_c=[0] * 6,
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


def args_for(tmp_path, limits):
    config = tmp_path / "approved-local.json"
    config.write_text(json.dumps(asdict(limits)))
    return [
        "--limits", str(config), "--start-base-m", *map(str, START),
        "--delta-mm", *map(str, DELTA_MM),
    ]


def test_cli_default_only_previews_and_execute_needs_confirmation(cli, limits, tmp_path, monkeypatch, capsys):
    open_robot = Mock(side_effect=AssertionError("attempted FCI access"))
    monkeypatch.setattr(cli, "open_robot", open_robot)
    args = args_for(tmp_path, limits)
    assert cli.main(args) == 0
    preview = json.loads(capsys.readouterr().out)
    assert preview["execution_disabled"] is True
    assert preview["target_ee_position_base_m"] == pytest.approx((0.251, 0.125, 0.5))
    assert cli.main(args + ["--execute", "--log", str(tmp_path / "move.jsonl")]) == 1
    assert not (tmp_path / "move.jsonl").exists()
    open_robot.assert_not_called()


@pytest.mark.parametrize("delta", [(0, 0, 0), (1, 1, 0), (2.01, 0, 0), (math.nan, 0, 0), (0.4, 0, 0)])
def test_bad_delta_and_position_tolerance_fail_before_open(cli, limits, delta):
    with pytest.raises(ValueError):
        cli.plan(START, delta, limits)


def test_workspace_and_software_caps(cli, limits):
    with pytest.raises(ValueError, match="workspace"):
        cli.plan((0.9995, 0.125, 0.5), DELTA_MM, limits)
    with pytest.raises(ValueError, match="max_acceleration"):
        replace(limits, max_acceleration_m_s2=0.051)
    with pytest.raises(ValueError, match="max_speed"):
        replace(limits, safety=replace(limits.safety, max_speed_m_s=0.011))


def test_one_confirmed_move_holds_orientation_and_records_completion(cli, limits, sdk, tmp_path, monkeypatch):
    robot = Robot([state(100), state(150)] + [
        state(150 + i * 50, dx=i * 0.0002, mode="Move" if i < 5 else "Idle")
        for i in range(1, 6)
    ], [False] * 4 + [True])
    open_robot = Mock(return_value=(sdk, robot))
    monkeypatch.setattr(cli, "open_robot", open_robot)
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock-address")
    log = tmp_path / "move.jsonl"
    args = args_for(tmp_path, limits) + [
        "--execute", "--confirm-fci-and-collision-settings", "--log", str(log),
    ]
    assert cli.main(args) == 0
    robot.move.assert_called_once_with("motion", asynchronous=True)
    robot.stop.assert_not_called()
    sdk.Affine.assert_called_once()
    assert sdk.Affine.call_args.kwargs["translation"] == pytest.approx((0.251, 0.125, 0.5))
    assert sdk.Affine.call_args.kwargs["quaternion"] == pytest.approx((0, 0, math.sqrt(0.5), math.sqrt(0.5)))
    sdk.CartesianMotion.assert_called_once_with(
        "affine", "absolute", relative_dynamics_factor="dynamics", return_when_finished=True,
    )
    sdk.RelativeDynamicsFactor.assert_called_once_with(*limits.dynamics_factors)
    events = [json.loads(row) for row in log.read_text().splitlines()]
    assert [row["event"] for row in events] == ["before", "after", "completed"]
    assert log.stat().st_mode & 0o777 == 0o600
    assert cli.main(args) == 1
    open_robot.assert_called_once()
    robot.move.assert_called_once()


@pytest.mark.parametrize("second", [state(100), state(300), state(150, dx=0.001), state(150, mode="Move")])
def test_bad_preflight_never_submits(cli, limits, sdk, second):
    robot = Robot([state(100), second], [])
    with pytest.raises(RuntimeError):
        cli.run_once(sdk, robot, limits, START, DELTA_MM, Mock())
    robot.move.assert_not_called()
    robot.stop.assert_not_called()


@pytest.mark.parametrize("result, motion_state, error", [
    (KeyboardInterrupt(), None, KeyboardInterrupt),
    (RuntimeError("SDK error"), None, RuntimeError),
    (False, state(150), RuntimeError),
    (False, state(200, dx=0.0015), RuntimeError),
])
def test_motion_interrupt_failure_and_stale_state_stop_without_retry(cli, limits, sdk, result, motion_state, error):
    robot = Robot([state(100), state(150), motion_state], [result])
    with pytest.raises(error):
        cli.run_once(sdk, robot, limits, START, DELTA_MM, Mock())
    robot.move.assert_called_once()
    robot.stop.assert_called_once()
    robot.join_motion.assert_called_once_with(timeout=cli.STOP_WAIT_S)


def test_timeout_stops_and_does_not_repeat_translation(cli, limits, sdk):
    robot = Robot([state(100), state(150)], [False])
    with pytest.raises(RuntimeError, match="timed out"):
        cli.run_once(sdk, robot, replace(limits, motion_timeout_s=0.001), START, DELTA_MM, Mock())
    robot.move.assert_called_once()
    robot.stop.assert_called_once()


def test_sdk_gate_and_exact_existing_collision_settings(cli, limits, monkeypatch):
    construct = Mock()
    check = Mock(return_value={"matches_target_python_abi_and_versions": False})
    monkeypatch.setitem(sys.modules, "check_franky_readonly", SimpleNamespace(check_sdk=check))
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
        default_torque_threshold=limits.existing_uniform_torque_threshold_nm,
        default_force_threshold=limits.existing_uniform_force_threshold_n,
        realtime_config="enforce",
    )


def test_joined_motion_must_reach_target(cli, limits, sdk):
    robot = Robot([state(100), state(150), state(200)], [True])
    emit = Mock()
    with pytest.raises(RuntimeError, match="target tolerance"):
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
    ("O_T_EE_c", state(150, dx=0.0005).O_T_EE_c),
    pytest.param("O_T_EE_c", state(150, dx=0.00060).O_T_EE_c, id="0.60-mm-planner-gap"),
    ("O_dP_EE_c", [0.001, 0, 0, 0, 0, 0]),
    ("O_ddP_EE_c", [0.001, 0, 0, 0, 0, 0]),
    ("O_T_EE_c", None),
])
def test_commanded_seed_disagreement_aborts_before_move(cli, limits, sdk, field, value):
    before = state(150)
    setattr(before, field, value)
    robot = Robot([state(100), before], [])
    with pytest.raises((ValueError, RuntimeError), match="planner start|O_T_EE_c"):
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
