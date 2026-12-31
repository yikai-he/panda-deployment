import json
import math
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

import pytest

from helpers.limits import equal_positions

from scripts import panda_hardware_controller as hardware
from maintenance import episode_reset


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
    template = Path(hardware.__file__).resolve().parents[1] / "maintenance/configs/episode_reset.example.json"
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
    assert "Episode reset retired" in capsys.readouterr().err
    backend.assert_not_called()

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
    from maintenance.preview_cartesian_home import preview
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
    from maintenance.preview_cartesian_home import preview
    config, _, args = reset_files
    limits = hardware.Limits.load(Path(args[3]))
    result = preview(home_recording(), config, limits)
    assert len(result["segments"]) == 3 and not result["route_validated"]
    assert result["execution_disabled"] and not result["blockers"]
    with pytest.raises(ValueError):
        preview([], config, limits)
    with pytest.raises(ValueError):
        preview(["libfranka: connection refused"], config, limits)
