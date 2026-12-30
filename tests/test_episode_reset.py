import json
import math
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from helpers.limits import equal_positions

from scripts import panda_hardware_controller as hardware
from panda_deployment import episode_reset


@pytest.fixture
def reset_files(tmp_path):
    start = [0.25, 0.125, 0.5]
    limits = tmp_path / "limits.json"
    limits.write_text(json.dumps({
        "workspace_min_base_m": [0, 0, 0], "workspace_max_base_m": [1, 1, 1], "position_limits": equal_positions(0.02),
        "existing_uniform_torque_threshold_nm": 1, "existing_uniform_force_threshold_n": 1,
    }))
    config = tmp_path / "reset.json"
    plan = {
        "entry_ee_position_base_m": start,
        "entry_tolerance_m": 0.005,
        "return_waypoints_base_m": [[0.26, 0.125, 0.5], [0.27, 0.125, 0.5]],
        "initial_ee_position_base_m": [0.275, 0.125, 0.5],
        "ee_quaternion_base_xyzw": [0, 0, 0, 1],
        "gripper": {"position": 10, "speed": 20, "force": 5},
    }
    config.write_text(json.dumps(plan))
    args = ["reset", "--dry-run", "--limits", str(limits), "--config", str(config),
            "--start-ee-base-m", *map(str, start)]
    return config, plan, args


def test_reset_dry_run_previews_every_segment_and_final_gripper_setting(reset_files, monkeypatch, capsys):
    _, plan, args = reset_files
    backend = Mock()
    monkeypatch.setattr(hardware, "open_robot", backend)
    assert hardware.main(args) == 0
    result = json.loads(capsys.readouterr().out)
    assert result["execution_disabled"] and result["frame"] == "robot_base"
    assert [segment["target_ee_position_base_m"] for segment in result["segments"]] == [
        *plan["return_waypoints_base_m"], plan["initial_ee_position_base_m"],
    ]
    assert result["gripper_after_return"] == {"rPR": 10, "rSP": 20, "rFR": 5}
    backend.assert_not_called()


@pytest.mark.parametrize(("field", "value", "reason"), [
    ("initial_ee_position_base_m", [0.32, 0.125, 0.5], "reset segment 3"),
    ("return_waypoints_base_m", [[0.26, 0.125, 1.01]], "reset segment 1"),
    ("entry_ee_position_base_m", [0.256, 0.125, 0.5], "outside the approved reset entry"),
    ("gripper", {"position": None, "speed": 20, "force": 5}, "register bytes"),
])
def test_dry_run_rejects_an_invalid_return_before_connecting(reset_files, monkeypatch, capsys, field, value, reason):
    config, plan, args = reset_files
    plan[field] = value
    config.write_text(json.dumps(plan))
    backend = Mock()
    monkeypatch.setattr(hardware, "open_robot", backend)
    assert hardware.main(args) == 1
    assert reason in capsys.readouterr().err
    backend.assert_not_called()


def test_reference_template_contains_no_executable_target():
    template = Path(hardware.__file__).resolve().parents[1] / "configs/episode_reset.example.json"
    data = json.loads(template.read_text())
    assert data["entry_ee_position_base_m"] is None
    assert data["initial_ee_position_base_m"] is None
    assert data["return_waypoints_base_m"] == []


def test_reset_config_cannot_enable_motion_in_state_only_mode(reset_files, monkeypatch, capsys):
    config, _, _ = reset_files
    backend = Mock()
    monkeypatch.setattr(hardware, "open_robot", backend)
    assert hardware.main(["serve", "--limits", str(config), "--confirm-fci-and-collision-settings",
                          "--ros-mode", "state-only", "--reset-config", str(config)]) == 1
    assert "requires action-xyz or action-task" in capsys.readouterr().err
    backend.assert_not_called()


RECORDED_START = (0.6616979, -0.0412927, 0.2377175)
RECORDED_TARGET = (0.662516, -0.0414817, 0.260)
RECORDED_LANDING = (0.661342, -0.0412345, 0.256942)


@pytest.mark.parametrize("separate_box", [False, True])
@pytest.mark.parametrize(("reset", "configured_tolerance", "landed", "accepted", "next_step_blocked", "home_drift"), [
    pytest.param(True, None, RECORDED_LANDING, False, False, 0, id="reset-default-rejects-trace"),
    pytest.param(True, 0.004, RECORDED_LANDING, True, False, 0, id="reset-override-accepts-trace"),
    pytest.param(True, 0.004, RECORDED_LANDING, True, False, 0.001, id="reset-refuses-home-drift-before-gripper"),
    pytest.param(True, 0.004, RECORDED_LANDING, True, True, 0, id="reset-rechecks-next-step-with-measured-gap"),
    pytest.param(False, 0.004, RECORDED_LANDING, False, False, 0, id="point-to-point-keeps-default"),
    pytest.param(True, 0.025, RECORDED_START, False, False, 0, id="reset-still-requires-progress"),
])
def test_recorded_reset_waypoint_landing(reset_files, caplog, separate_box, reset, configured_tolerance, landed, accepted,
                                         next_step_blocked, home_drift):
    config, data, args = reset_files
    limits = replace(hardware.Limits.load(Path(args[3])), workspace_min=(0, -0.1, 0), **equal_positions(0.045))
    home = (RECORDED_TARGET[0], RECORDED_TARGET[1], 0.3018 if next_step_blocked else 0.265)
    data.update(entry_ee_position_base_m=RECORDED_START, return_waypoints_base_m=[RECORDED_TARGET],
                initial_ee_position_base_m=home)
    if configured_tolerance is not None:
        data["landing_tolerance_m"] = configured_tolerance
    if reset and separate_box:
        # The replay starts below the task floor, inside the reviewed reset box.
        limits = replace(limits, workspace_min=(0, -0.1, 0.25))
        data["reset_workspace_base_m"] = dict(min=[0.6, -0.1, 0.23], max=[0.7, 0, 0.31], review="fixture")
    config.write_text(json.dumps(data))
    plan = episode_reset.ResetPlan.load(config, limits)
    assert plan.landing_tolerance_m == configured_tolerance

    sdk = Mock()
    sdk.Affine.side_effect = lambda *, translation, quaternion: translation
    sdk.CartesianMotion.side_effect = lambda target, *args, **kwargs: target
    robot = Mock()
    robot.poll_motion.return_value = True
    results = []
    controller = hardware.Controller(sdk, robot, limits, results.append)
    controller._admission_issue = Mock(wraps=controller._admission_issue)
    zero_twist = SimpleNamespace(linear_m_s=(0,) * 3, angular_rad_s=(0,) * 3)
    restoring = False

    def replay_stationary_sample():
        count = robot.move.call_count
        home_landing = (*home[:2], home[2] - 0.0032 - (home_drift if restoring else 0))
        measured = RECORDED_START if count == 0 else landed if count == 1 else home_landing
        commanded = RECORDED_START if count == 0 else RECORDED_TARGET if count == 1 else home
        controller.raw = SimpleNamespace(O_T_EE_c=(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, *commanded, 1),
                                         O_ddP_EE_c=(0,) * 6, joint_contact=(0,) * 7, joint_collision=(0,) * 7,
                                         cartesian_contact=(0,) * 6, cartesian_collision=(0,) * 6)
        controller.sample = SimpleNamespace(ee_position_base_m=measured, ee_quaternion_base_xyzw=plan.orientation,
                                            joint_velocities_rad_s=(0,) * 7, robot_mode="Idle", current_errors=(),
                                            estimated_cartesian_velocity_base=zero_twist,
                                            commanded_cartesian_velocity_base=zero_twist,
                                            host_observed_monotonic_ns=time.monotonic_ns(), robot_time_ms=1)
        controller.measurement = hardware.RobotMeasurement(time.time_ns(), measured, plan.orientation,
                                                           (0,) * 7, (0,) * 7, (0,) * 6, 0.04)

    controller.read = replay_stationary_sample
    if reset:
        def restore_gripper(monitor):
            nonlocal restoring
            restoring = True
            monitor(False)

        def run_reset():
            return episode_reset.execute_episode_reset(controller, plan, lambda: False, Mock(), lambda: True,
                                                  restore_gripper)

        if plan.workspace:
            controller.read()
            assert "outside" in controller._admission_issue()
            result, _ = episode_reset.prepare_reset_preview(controller, plan, False, Mock(), lambda: True)
            assert result["reset_workspace_base_m"]["review"] == "fixture"
            assert controller.limits is limits
            with pytest.raises(RuntimeError, match="preview interrupted"):
                episode_reset.prepare_reset_preview(controller, plan, True,
                                               Mock(side_effect=RuntimeError("preview interrupted")), lambda: True)
            assert controller.limits is limits
            controller._admission_issue.reset_mock()
        if next_step_blocked:
            with pytest.raises(RuntimeError, match="initial EE gap plus requested translation exceeds the step limit"):
                run_reset()
            assert robot.move.call_count == 1 and controller.status == "stopped"
        elif home_drift:
            with pytest.raises(RuntimeError, match="EE drifted from the reset endpoint"):
                run_reset()
            assert robot.move.call_count == 2 and controller.status == "stopped"
        elif accepted:
            run_reset()
            assert robot.move.call_count == 2 and controller.status == "disarmed"
            assert controller._admission_issue.call_count == 2
            assert results[-1].final_error_m == pytest.approx(0.0032)
        else:
            with pytest.raises(RuntimeError, match="target_not_reached"):
                run_reset()
            assert robot.move.call_count == 1
    else:
        controller.read()
        assert controller.arm() is None
        command = hardware.RobotCommand(controller.session_id, 1, time.time_ns(),
                                        hardware.COMMAND_TTL_NS, RECORDED_TARGET, plan.orientation)
        assert controller.submit(hardware.encode(command), lambda: False).accepted
        for _ in range(2):
            controller.read()
            controller.supervise()

    assert controller.limits is limits
    error = math.dist(landed, RECORDED_TARGET)
    assert results[0].final_error_m == pytest.approx(error)
    assert results[0].reason == (None if accepted else "target_not_reached")
    if reset and not accepted:
        tolerance = configured_tolerance or max(0.001, 0.05 * math.dist(RECORDED_START, RECORDED_TARGET))
        assert "target_not_reached reset_waypoint=1" in caplog.text
        assert f"target_ee_base_m={RECORDED_TARGET} actual_ee_base_m={landed}" in caplog.text
        assert f"error_m={error:.9g} landing_tolerance_m={tolerance:.9g}" in caplog.text
    else:
        assert "target_not_reached reset_waypoint=" not in caplog.text


@pytest.fixture
def dynamic_files(reset_files, reset_validator):
    config, _, args = reset_files
    validator, mode = reset_validator
    data = {
        "mode": "dynamic",
        "start_region_base_m": {"min": [0.2, 0.1, 0.4], "max": [0.4, 0.3, 0.52]},
        "clearance_region_base_m": {"min": [0.19, 0.09, 0.54], "max": [0.41, 0.31, 0.56]},
        "clearance_z_base_m": 0.55,
        "initial_ee_position_base_m": [0.275, 0.125, 0.5],
        "landing_tolerance_m": 0.004,
        "ee_quaternion_base_xyzw": [0, 0, 0, 1],
        "gripper": {"position": 10, "speed": 20, "force": 5},
        "validator_executable": validator.name,
    }
    config.write_text(json.dumps(data))
    limits = hardware.Limits.load(Path(args[3]))
    plan = episode_reset.ResetPlan.load(config, limits)
    state = episode_reset.ResetState((0.25, 0.125, 0.5), (0.25, 0.125, 0.5),
                                     plan.orientation, plan.orientation, (0,) * 7, 30, 123)
    return config, data, mode, limits, plan, state


@pytest.mark.parametrize(("measured", "commanded"), [
    ((0.25, 0.125, 0.5), (0.25, 0.125, 0.5)),
    ((0.38, 0.2, 0.42), (0.365, 0.2, 0.42)),
    ((0.2, 0.3, 0.52), (0.2, 0.3, 0.52)),
])
def test_dynamic_route_lifts_traverses_and_lowers_from_live_state(dynamic_files, measured, commanded):
    _, data, _, limits, plan, state = dynamic_files
    assert plan.landing_tolerance_m == data["landing_tolerance_m"]
    state = replace(state, measured_ee_base_m=measured, commanded_ee_base_m=commanded)
    targets, segments, windows, motion_windows = plan.prepare_dynamic(state, limits, lambda: None)
    assert targets[-1] == tuple(data["initial_ee_position_base_m"])
    assert segments[0]["from_measured_base_m"] == measured
    assert segments[0]["from_commanded_base_m"] == commanded
    assert segments[0]["commanded_distance_m"] + math.dist(measured, commanded) <= limits.translation_budget_m
    assert len(segments) == len(motion_windows) == len(windows) - 1
    assert all(segment["commanded_distance_m"] < limits.translation_budget_m for segment in segments)
    plane = data["clearance_z_base_m"]
    assert (*commanded[:2], plane) in targets and (*targets[-1][:2], plane) in targets
    for segment in segments:
        origin = segment["from_commanded_base_m"]
        end = segment["target_ee_position_base_m"]
        if origin[:2] != end[:2]:
            assert origin[2] == end[2] == plane
            assert all(plan.dynamic.clearance.contains(point) for point in (origin, end))


@pytest.mark.parametrize(("field", "value", "reason"), [
    ("measured_ee_base_m", (0.18, 0.125, 0.5), "approved reset start region"),
    ("commanded_ee_base_m", (0.18, 0.125, 0.5), "approved reset start region"),
    ("measured_ee_base_m", (0.275, 0.125, 0.5), "no Cartesian reset step budget"),
    ("commanded_ee_quaternion_xyzw", (0, 0, 1, 0), "approved reset orientation"),
    ("measured_joint_positions_rad", (2,) * 7, "validated reset route window"),
])
def test_dynamic_reset_rejects_unvalidated_start(dynamic_files, field, value, reason):
    _, _, _, limits, plan, state = dynamic_files
    with pytest.raises(ValueError, match=reason):
        plan.prepare_dynamic(replace(state, **{field: value}), limits, lambda: None)


@pytest.mark.parametrize(("field", "value", "reason"), [
    ("clearance_z_base_m", 0.49, "clearance plane"),
    ("clearance_region_base_m", {"min": [0, 0, 0.54], "max": [1.01, 1, 0.56]}, "approved workspace"),
    ("validator_executable", "missing-validator", "validator is not executable"),
])
def test_dynamic_reset_requires_locally_configured_regions_and_validator(dynamic_files, field, value, reason):
    config, data, _, limits, _, _ = dynamic_files
    data[field] = value
    config.write_text(json.dumps(data))
    with pytest.raises(ValueError, match=reason):
        episode_reset.ResetPlan.load(config, limits)


@pytest.mark.parametrize(("mode", "reason"), [
    ("joint", "did not certify"), ("tool", "did not certify"), ("collision", "did not certify"),
    ("partial", "state_windows"), ("stale", "did not certify"), ("unavailable", "validator failed"),
    ("slow", "validator timed out"), ("outside-clearance", "leaves the approved clearance region"),
])
def test_dynamic_reset_rejects_uncertified_route(dynamic_files, monkeypatch, mode, reason):
    _, _, mode_file, limits, plan, state = dynamic_files
    mode_file.write_text(mode)
    if mode == "slow":
        monkeypatch.setattr(episode_reset, "VALIDATOR_TIMEOUT_S", 0.2)
    with pytest.raises((ValueError, RuntimeError), match=reason):
        plan.prepare_dynamic(state, limits, lambda: None)


def test_dynamic_validation_polls_for_stop_and_can_be_interrupted(dynamic_files):
    _, _, mode_file, limits, plan, state = dynamic_files
    mode_file.write_text("slow")
    monitor = Mock(side_effect=[None, RuntimeError("local stop")])
    with pytest.raises(RuntimeError, match="local stop"):
        plan.prepare_dynamic(state, limits, monitor)
    assert monitor.call_count == 2


@pytest.mark.parametrize("override", [
    None, {}, {"review": " "}, {"max": [0.26, 0.2, 0.6]}, {"min": [0.24, 0, 0.6]},
    {"min": [0.24, 0, float("nan")]}, {"max_speed_m_s": 1.0},
])
def test_reset_box_rejects_bad_review_geometry_or_other_overrides(reset_files, override):
    config, data, args = reset_files
    box = dict(min=[0.24, 0, 0.4], max=[0.3, 0.2, 0.6], review="fixture")
    data["reset_workspace_base_m"] = dict(box, **override) if override else override
    config.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        episode_reset.ResetPlan.load(config, hardware.Limits.load(Path(args[3])))


def test_dynamic_workspace_reaches_validator_without_changing_task_limits(dynamic_files, monkeypatch):
    config, data, _, limits, _, state = dynamic_files
    task = replace(limits, workspace_min=(0.26, 0, 0))
    assert not task.contains(state.measured_ee_base_m)
    with pytest.raises(ValueError, match="workspace"):
        episode_reset.ResetPlan.load(config, task)
    data["reset_workspace_base_m"] = dict(min=[0.18, 0, 0.39], max=[0.42, 0.4, 0.57], review="fixture")
    config.write_text(json.dumps(data))
    plan = episode_reset.ResetPlan.load(config, task)
    validate = Mock(wraps=episode_reset.validate_route)
    monkeypatch.setattr(episode_reset, "validate_route", validate)
    plan.prepare_dynamic(state, task, lambda: None)
    expected = replace(task, workspace_min=(0.18, 0, 0.39), workspace_max=(0.42, 0.4, 0.57))
    assert validate.call_args.args[1]["limits"] == expected.validator_limits()
    assert plan.limits_for_reset(task) == expected
    assert not task.contains(state.measured_ee_base_m)


def home_recording(flip=False):
    pos = [0.25, 0.125, 0.5]
    pose = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, *pos, 1]
    command = pose.copy()
    if flip:
        command[5] = command[10] = -1
    return [json.dumps(dict(O_T_EE=pose, O_T_EE_c=command, q=[0]*7, dq=[0]*7,
                            O_dP_EE_c=[0]*6, O_ddP_EE_c=[0]*6, robot_mode="Idle",
                            current_errors=[], joint_collision=[0]*7, joint_contact=[0]*7,
                            cartesian_collision=[0]*6, cartesian_contact=[0]*6, time=t))
            for t in (100, 120)]


def test_recording_refuses_flipped_command_and_missing_feedback(dynamic_files):
    from scripts.preview_cartesian_home import preview
    config, _, mode, limits, _, _ = dynamic_files
    result = preview(home_recording(True), config, limits, 30, 123)
    assert result["measured_to_command_deg"] == pytest.approx(180)
    assert result["blockers"] and not result["segments"]
    assert "gPO" in preview(home_recording(), config, limits)["blockers"][0]
    assert "timestamp" in preview(home_recording(), config, limits, 30)["blockers"][0]
    result = preview(home_recording(), config, limits, 30, 123)
    assert result["route_validated"] and result["segments"] and result["execution_disabled"]
    mode.write_text("collision")
    result = preview(home_recording(), config, limits, 30, 123)
    assert result["blockers"] and not result["segments"] and not result["route_validated"]


def test_recording_fixed_home_and_bad_data(reset_files):
    from scripts.preview_cartesian_home import preview
    config, _, args = reset_files
    limits = hardware.Limits.load(Path(args[3]))
    result = preview(home_recording(), config, limits)
    assert len(result["segments"]) == 3 and not result["route_validated"]
    assert result["execution_disabled"] and not result["blockers"]
    with pytest.raises(ValueError):
        preview([], config, limits)
    with pytest.raises(ValueError):
        preview(["libfranka: connection refused"], config, limits)


@pytest.fixture
def requests_for_reset(monkeypatch):
    from threading import Event

    stop = Event()
    plan = SimpleNamespace(config_sha256="approved")
    controller = SimpleNamespace(status="stopped", fault_reason=None, limits=SimpleNamespace(timeout=2))
    requests = episode_reset.ResetRequests(plan, controller, stop, stop.is_set, Mock())
    monkeypatch.setattr(episode_reset, "prepare_reset_preview", Mock(return_value=({}, "route")))
    return requests


def test_reset_confirmation_is_bound_to_sender_token_and_one_stop(requests_for_reset):
    requests = requests_for_reset
    requests.queue_preview("client", b"interactive")
    assert requests.stop.is_set()
    requests.cancel()
    requests.stop.clear()
    requests.show_preview(False, Mock(), Mock())
    token = requests.reply.call_args.args[1]["confirmation_token"].encode()
    requests.confirm("other", 1, token)
    requests.confirm("client", 1, b"wrong")
    assert requests.take() is None
    requests.confirm("client", 1, token)
    assert requests.take() == ("client", "route")
    requests.confirm("client", 2, token)
    assert requests.take() is None


def test_stop_revokes_confirmed_reset_and_rejects_replayed_stamp(requests_for_reset):
    requests = requests_for_reset
    requests.queue_preview("client", b"interactive")
    requests.stop.clear()
    requests.show_preview(False, Mock(), Mock())
    token = requests.reply.call_args.args[1]["confirmation_token"].encode()
    requests.confirm("client", 5, token)
    requests.cancel()
    requests.reply.assert_called_with("client", {"error": "episode reset interrupted"})
    requests.request(5)
    assert requests.take() is None


@pytest.mark.parametrize("digest,active", [(b"wrong", False), (b"approved", True)])
def test_preview_refused_before_route_validation(requests_for_reset, digest, active):
    requests = requests_for_reset
    requests.queue_preview("client", digest)
    requests.show_preview(active, Mock(), Mock())
    assert "error" in requests.reply.call_args.args[1]
    episode_reset.prepare_reset_preview.assert_not_called()


def test_reset_socket_checks_digest_age_and_duplicates(requests_for_reset):
    requests = requests_for_reset
    channel = Mock()
    stamp = time.monotonic_ns()
    def poll(message):
        channel.recvfrom.side_effect = [(message, "client"), BlockingIOError()]
        hardware.ipc.poll_xyz_access(channel, False, requests.stop, reset=requests)
        return requests.take()

    assert poll(f"reset {stamp} wrong".encode()) is None
    assert poll(b"reset 1 approved") is None
    message = f"reset {stamp} approved".encode()
    assert poll(message) == (None, None)
    assert poll(message) is None
