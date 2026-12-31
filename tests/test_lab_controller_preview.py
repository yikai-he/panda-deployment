"""Lab live decision to controller preview, no ROS or hardware."""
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
        with pytest.raises(ValueError, match="preview only|hardware task"):
            hardware.validate_interfaces(adapter, object, object, 8)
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


@pytest.mark.parametrize("flag, expected", [
    ("--state-only", hardware.ExecutionMode.STATE_ONLY),
    ("--preview-only", hardware.ExecutionMode.PREVIEW),
])
def test_builtin_reach_read_only_launch(monkeypatch, flag, expected):
    import sys

    ros = SimpleNamespace(init_node=Mock())
    monkeypatch.setitem(sys.modules, "rospy", ros)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=str))
    monkeypatch.setitem(sys.modules, "std_srvs.srv", SimpleNamespace(Trigger=object, TriggerResponse=object))
    # No Robotiq output message available in this read-only environment.
    monkeypatch.setitem(sys.modules, "robotiq_2f_gripper_control.msg",
                        SimpleNamespace(Robotiq2FGripper_robot_input=object))
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock-address")
    for key in ("check_ros_transport", "check_names", "run_controller"):
        monkeypatch.setattr(hardware, key, Mock())
    monkeypatch.setattr(hardware, "open_robot", Mock(return_value=(object(), object())))
    monkeypatch.setattr(hardware.Limits, "load", Mock(side_effect=AssertionError))

    def launch(args, cwd):
        options = dict(a.split(":=", 1) for a in args[3:])
        assert options["ros_mode"] == "state-only" and options["lab_task"] == "reach"
        assert "limits" not in options and options["confirm_fci_and_collision_settings"] == "true"
        return hardware.main(["serve", "--confirm-fci-and-collision-settings", "--limits", "",
                              "--ros-mode", options["ros_mode"], "--lab-task", options["lab_task"],
                              "--policy-hz", options["policy_hz"], "--robotiq-feedback", options["robotiq_feedback"],
                              "--action-preview-config", options.get("action_preview_config", "")])

    monkeypatch.setattr(lab_task.subprocess, "call", launch)
    assert lab_task.main("controller", ["--task", "reach", flag, "--confirm-fci-and-collision-settings"]) == 0
    limits = hardware.run_controller.call_args.args[4]
    assert limits == hardware.load_lab_controller("reach", None)[1]
    assert limits.configuration_path == "builtin://lab/reach"
    kw = hardware.run_controller.call_args.kwargs
    assert kw["robotiq_output_type"] is None
    assert kw["auto_ready"] is False
    assert hardware.validate_interfaces(**{key: value for key, value in kw.items()
                                           if key not in ("trace_dir", "auto_ready")}) == expected
    if flag == "--preview-only":
        assert tuple(kw["preview_adapter"].tcp_offset_in_ee) == limits.tcp_offset_ee_m


def test_reach_read_only_rejects_conflicts_before_connect(monkeypatch, tmp_path):
    launch, connect = Mock(), Mock()
    monkeypatch.setattr(lab_task.subprocess, "call", launch)
    monkeypatch.setattr(hardware, "open_robot", connect)
    confirm = "--confirm-fci-and-collision-settings"
    path = tmp_path / "wrong.yaml"
    path.write_text("task: reach\nlab_preview_task: reach\ntcp_offset_ee_m: [0, 0, -0.07]\n")
    for flag in ("--state-only", "--preview-only"):
        for bad in ([], [confirm, "--start"], [confirm, "--episode", str(path)], [confirm, "--action", "0","0","0","1"]):
            with pytest.raises(SystemExit):
                lab_task.main("controller", ["--task", "reach", flag, *bad])
        with pytest.raises(SystemExit):
            lab_task.main("controller", ["--task", "hammer", flag, confirm, "--episode", str(path)])
    with pytest.raises(SystemExit):
        lab_task.main("controller", ["--task", "hammer", "--state-only", confirm])
    launch.assert_not_called()
    for bad in (["--limits", "legacy.json"], ["--reset-config", "reset.json"],
                ["--action-preview-config", str(path), "--robotiq-feedback", "true"]):
        assert hardware.main(["serve", confirm, "--lab-task", "reach", "--ros-mode", "state-only", *bad]) == 1
    connect.assert_not_called()


def test_reach_preview_uses_current_workspace_for_candidate():
    adapter, limits = hardware.load_lab_controller("reach", None)
    request = ActionPreview(SID, 2, "f"*32, [-.669063, .999201, .76098, 1], policy_task=adapter.policy_task)

    def evaluate(x):
        m = RobotMeasurement(1, (x, -.037875, .14842), (0, 0, 0, 1), (0,)*7, (0,)*7, (0,)*6, 0.,
                             robot_mode="Idle")
        pose = np.eye(4)
        pose[:3, 3] = m.ee_position_base_m
        ctrl = SimpleNamespace(session_id=SID, measurement=m, mode=hardware.ExecutionMode.PREVIEW,
                               limits=limits, raw=SimpleNamespace(O_T_EE_c=pose.flatten(order="F").tolist()))
        return hardware.preview_action(ctrl, adapter, request, [(2, time.monotonic_ns(), m)], 0)[0]

    result = evaluate(.50)  # Outside the former Home +/-20 mm box.
    assert result["preview_accepted"] and result["execution_disabled"]
    assert result["candidate_ee_target_base_m"][0] == pytest.approx(.51998402)
    outside = evaluate(limits.workspace_max[0] + .001)
    assert not outside["preview_accepted"] and outside["execution_disabled"]


@pytest.mark.parametrize("task", ["reach", "button", *DYNAMIC_TASKS])
def test_reviewed_home_launch_xml(monkeypatch, task, tmp_path):
    import shlex
    import sys
    import xml.etree.ElementTree as ET

    from scripts import lab_session
    ros = Mock()
    monkeypatch.setitem(sys.modules, "rospy", ros)
    monkeypatch.setattr(lab_session, "XYZ_SOCKET", tmp_path / "fake.sock")
    monkeypatch.setattr(lab_session, "graph", lambda _: ([], [], []))
    waiter = Mock()
    monkeypatch.setattr(lab_session, "run_once", waiter)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=str))
    monkeypatch.setitem(sys.modules, "std_srvs.srv", SimpleNamespace(Trigger=object, TriggerResponse=object))
    monkeypatch.setitem(sys.modules, "robotiq_2f_gripper_control.msg", SimpleNamespace(
        Robotiq2FGripper_robot_input=object, Robotiq2FGripper_robot_output=object))
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock-address")
    monkeypatch.setattr(lab_task.os, "tcgetpgrp", lambda fd: lab_task.os.getpgrp())
    monkeypatch.setattr("panda_deployment.robot_state.XYZ_SOCKET", tmp_path / "fake.sock")
    monkeypatch.setattr(lab_task.sys.stdin, "isatty", lambda: True)
    for name in ("check_ros_transport", "check_names", "run_controller", "load_gripper_profile"):
        monkeypatch.setattr(hardware, name, Mock())
    monkeypatch.setattr(hardware, "open_robot", Mock(return_value=(object(), object())))

    process = Mock()

    def launch(args, cwd):
        assert args[0] == "roslaunch"
        xml = ET.parse(cwd / "launch" / args[2])
        params = {a.get("name"): a.get("default") for a in xml.findall("arg")}
        params.update(a.split(":=", 1) for a in args[3:])
        command = xml.find("node").get("args")
        for name, value in params.items():
            command = command.replace("$(arg " + name + ")", value)
        argv = shlex.split(command)
        bad = argv.copy()
        bad[bad.index("--reviewed-home") + 1] = "reach" if task != "reach" else "button"
        assert hardware.main(bad) == 1
        hardware.open_robot.assert_not_called()
        process.wait.return_value = hardware.main(argv)
        process.poll.return_value = process.wait.return_value
        return process

    monkeypatch.setattr(lab_task.subprocess, "call", Mock(return_value=0))
    monkeypatch.setattr(lab_task.subprocess, "Popen", launch)
    assert lab_task.main("controller", ["--task", task, "--start", "--reviewed-home",
                                         "--confirm-fci-and-collision-settings"]) == 0
    waiter.assert_called_once_with(ros, str, task, preview=False, controller=process)
    hardware.open_robot.assert_called_once_with(hardware.Limits.lab_task(task), "mock-address", reviewed_task=task)
    kw = hardware.run_controller.call_args.kwargs
    assert kw["robotiq_output_type"] is object
    assert kw["preview_adapter"].policy_task == LAB_POLICY_IDS[task]
