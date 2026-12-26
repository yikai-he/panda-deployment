"""Lab-v3 live decision to controller preview, no ROS or hardware."""
import json
import time
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

from panda_deployment.control_protocol import ActionPreview, RobotMeasurement, encode, decode
from panda_deployment.lab_async import DecisionClock, Latest, StateHistory
from panda_deployment.lab_tasks import DYNAMIC_TASKS, LAB_POLICY_IDS, TASKS
from panda_deployment.perception.interfaces import TrackingStatus
from scripts import lab_task, panda_hardware_controller as hardware, ros_state_reader as reader

from helpers.perception import frame, poses, state

TABLE = [[0., 0., 0., -.08], [.08, 0., 0., -.06]]
SID = "a" * 32


@pytest.mark.parametrize("task", TASKS)
def test_controller_preview(task, tmp_path, monkeypatch):
    geometry = dict(pad_offsets_by_width_m=TABLE) if task in DYNAMIC_TASKS else dict(tcp_offset_ee_m=[0, 0, -.07])
    episode = tmp_path / "episode.yaml"
    episode.write_text(yaml.safe_dump(dict(task=task, **geometry)))
    limits = tmp_path / "limits.yaml"
    limits.touch()
    def launch(args, cwd):
        assert "ros_mode:=state-only" in args and "robotiq_feedback:=true" in args
        path = next(x.split(":=", 1)[1] for x in args if x.startswith("action_preview_config:="))
        from pathlib import Path
        with pytest.raises(ValueError, match="state-only"):
            hardware.load_preview_adapter(Path(path))
        return hardware.load_preview_adapter(Path(path), state_only=True)

    monkeypatch.setattr(lab_task.subprocess, "call", launch)
    adapter = lab_task.main("controller", ["--preview-only", "--task", task, "--episode", str(episode),
                                          "--limits", str(limits), "--confirm-fci-and-collision-settings"])
    label = LAB_POLICY_IDS[task]
    assert adapter.policy_task == label
    action = [.5, 0, 0, 0 if task in DYNAMIC_TASKS else 1]
    req = ActionPreview(SID, 2, "f"*32, action, policy_task=label)
    if task != "reach":
        with pytest.raises(ValueError, match="unsupported|tcp_offset_ee_m"):
            replace(req, execute_xyz=True, task=True)
        with pytest.raises(ValueError, match="preview only"):
            hardware.validate_interfaces(True, adapter, True, True, object, object, None, None, 8)
    width = .04 if task in DYNAMIC_TASKS else 0
    m = RobotMeasurement(1, (.4, 0, .2), (0, 0, 0, 1), (0,)*7, (0,)*7, (0,)*6, width, robot_mode="Idle")
    pose = np.eye(4)
    pose[:3, 3] = m.ee_position_base_m
    ctrl = SimpleNamespace(session_id=SID, measurement=m, mode=hardware.ExecutionMode.PREVIEW,
                           limits=SimpleNamespace(contains=lambda xyz: True, tracking_error_limit_m=.04),
                           raw=SimpleNamespace(O_T_EE_c=pose.flatten(order="F").tolist()))
    def preview(request):
        return hardware.preview_action(ctrl, adapter, decode(encode(request)), [(2, time.monotonic_ns(), m)], 0)[0]

    result = preview(req)
    assert result["preview_accepted"] and result["execution_disabled"]
    assert result["policy_hz"] == 8 and result["policy_task"] == label
    assert result["candidate_ee_target_base_m"] == pytest.approx([.4, -.01, .2])
    assert result["actual_tcp_base_m"] == pytest.approx([.4, 0, .13])
    assert result["candidate_robotiq_rpr"] == (128 if task in DYNAMIC_TASKS else 255)
    assert not preview(replace(req, policy_task=LAB_POLICY_IDS["reach" if task in DYNAMIC_TASKS else "hammer"]))["preview_accepted"]
    if task in DYNAMIC_TASKS:
        ctrl.measurement = replace(m, gripper_width_m=.08)
        assert preview(req)["actual_tcp_base_m"][2] == pytest.approx(.14)
    else:
        assert not preview(replace(req, action=[0,0,0,-1]))["preview_accepted"]
    ctrl.measurement = replace(m, gripper_width_m=.085)
    assert not preview(req)["preview_accepted"]


@pytest.mark.parametrize("source", ["mock", "native_sac", "bc"])
def test_async_controller_anchor_is_preview_only(source, tmp_path):
    task = "reach"
    decisions = Mock()
    decisions.observe.return_value = dict(preview=dict(task=task, source=source, execution_disabled=True,
                                                       masked_action=[0,0,0,1]))
    history = StateHistory(None)
    latest = Latest(poses(task, 1))
    stamp = time.monotonic_ns() - 10_000_000
    for i in (1, 2):
        history.add(dict(state(stamp + (2*i-3)*1000), status="ok", controller_session_id=SID,
                         controller_status="disarmed", controller_sequence=i))
        latest.publish(replace(frame(i), acquisition_monotonic_ns=stamp),
                       {k: replace(v, status=TrackingStatus.TRACKED) for k,v in poses(task, i).items()}, 1)
    result = DecisionClock(decisions).tick(latest.read(), history, time.monotonic_ns())
    assert result["scheduler"] == "tracking" and "policy" not in result
    if source == "mock":
        assert "controller_preview" not in result
        return
    log = tmp_path / "frames.jsonl"
    log.touch()
    preview = reader.live_policy_rows(log, preview_only=True)
    execute = reader.live_policy_rows(log, latest=True)
    assert next(preview) is next(execute) is None
    log.write_text(json.dumps(result) + "\n")
    record = next(preview)
    assert record["robot_state"]["controller_sequence"] == 2
    assert record["task"] == LAB_POLICY_IDS[task] and not reader.valid_policy(record)
    assert not next(execute)
    with log.open("a") as out:
        out.write(json.dumps(result) + '\n{"scheduler":"lost"}\n')
    assert not next(preview)
