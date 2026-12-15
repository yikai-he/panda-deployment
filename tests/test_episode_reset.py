import json
from pathlib import Path
from unittest.mock import Mock

import pytest

from scripts import panda_hardware_controller as hardware


@pytest.fixture
def reset_files(tmp_path):
    start = [0.25, 0.125, 0.5]
    limits = tmp_path / "limits.json"
    limits.write_text(json.dumps({
        "workspace_min_base_m": [0, 0, 0], "workspace_max_base_m": [1, 1, 1], "max_step_m": 0.02,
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
