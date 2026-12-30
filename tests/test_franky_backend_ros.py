import ast
import json
import logging
import math
import sys
import threading
import time
import uuid
from collections import deque
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree
from unittest.mock import Mock

import numpy as np
import pytest
from panda_deployment import controller as motion_controller, episode_reset, gripper

from helpers.limits import equal_positions

from panda_deployment.control_protocol import (
    ACTION_PREVIEW_RESULT_TOPIC, ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_TTL_NS, PUSH_TASK, REACH_TASK, ActionPreview, CommandReceipt,
    MotionResult, RobotCommand, RobotState, decode, encode,
)
from panda_deployment.franky_motion import Limits
from panda_deployment import franky_readonly
from panda_deployment.robot_state import LatestStateWriter, read_snapshot
from scripts import panda_hardware_controller as hardware
from scripts import ros_state_reader
from scripts.ros_state_reader import send_action_preview
from scripts.panda_hardware_controller import (
    ARM, COMMAND, RECEIPT, RESULT, ROBOTIQ_INPUT, ROBOTIQ_OUTPUT, STATE, STOP, check_ros_transport, run_controller,
    send_gripper, send_target,
)

from helpers.hardware import FakeRobot, FakeRos, reach_submission_fixture


def wait(get, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = get()
        if value is not None:
            return value
        time.sleep(0.005)
    raise AssertionError("timed out waiting for fake ROS feedback")


def matching(ros, topic, predicate):
    for message_topic, text in reversed(ros.messages):
        if topic == message_topic:
            value = decode(text)
            if predicate(value):
                return value
    return None


@pytest.fixture
def setup(tmp_path, monkeypatch, request):
    param = getattr(request, "param", None)
    if isinstance(param, int):
        monkeypatch.setattr(motion_controller, "ARM_WINDOW_NS", param)
    path = tmp_path / "synthetic.json"
    config = {
        "workspace_min_base_m": [0, 0, 0], "workspace_max_base_m": [1, 1, 1], "position_limits": equal_positions(0.02),
        "existing_uniform_torque_threshold_nm": 1, "existing_uniform_force_threshold_n": 1,
    }
    reach_task = param == "reach-task"
    if reach_task:
        config["approved_dynamics"] = {"max_speed_m_s": 0.010, "max_acceleration_m_s2": 0.025, "max_jerk_m_s3": 0.25}
        config["workspace_max_base_m"][0] = 0.260
    path.write_text(json.dumps(config))
    limits = Limits.load(path, require_approved_dynamics=reach_task)
    robot = FakeRobot()
    reset_mode = param in ("reset", "dynamic-reset")
    task_mode = param == "task" or reach_task or reset_mode
    execute_xyz = param == "xyz" or task_mode
    robot.stream = task_mode

    def cartesian_motion(affine, ref, **kwargs):
        if reset_mode and kwargs["return_when_finished"]:
            robot.stream = robot.hold = False
        assert ref == "absolute"
        if not robot.stream:
            assert kwargs["return_when_finished"]
        robot.finish_flags.append(kwargs["return_when_finished"])
        assert kwargs["relative_dynamics_factor"] == limits.dynamics_factors
        return affine[0]

    sdk = SimpleNamespace(
        Affine=lambda translation, quaternion: (translation, quaternion),
        ReferenceType=SimpleNamespace(Absolute="absolute"), RelativeDynamicsFactor=lambda *args: args,
        CartesianMotion=cartesian_motion, CartesianPoseStopMotion=lambda: "controlled_stop",
    )
    ros = FakeRos()
    errors = []
    preview_adapter = None
    reset_options = {}
    if reset_mode:
        ros.reset_config = tmp_path / "reset.json"
        data = {
            "entry_ee_position_base_m": [0.25, 0.125, 0.5], "entry_tolerance_m": 0.0005,
            "return_waypoints_base_m": [[0.2512, 0.125, 0.5]],
            "initial_ee_position_base_m": [0.2524, 0.125, 0.5],
            "ee_quaternion_base_xyzw": [0, 0, 0, 1],
            "gripper": {"position": 10, "speed": 20, "force": 5},
        }
        if param == "dynamic-reset":
            validator, ros.validator_mode = request.getfixturevalue("reset_validator")
            for key in ("entry_ee_position_base_m", "entry_tolerance_m", "return_waypoints_base_m"):
                del data[key]
            data.update(mode="dynamic", validator_executable=validator.name,
                        start_region_base_m={"min": [0.24, 0.12, 0.49], "max": [0.27, 0.13, 0.5]},
                        clearance_region_base_m={"min": [0.23, 0.11, 0.49], "max": [0.28, 0.14, 0.51]},
                        clearance_z_base_m=0.5)
        ros.reset_config.write_text(json.dumps(data))
        reset_options["reset_plan"] = episode_reset.ResetPlan.load(ros.reset_config, limits)
    if param == "hammer-preview":
        from panda_deployment.action_adapter import ActionAdapter
        preview_adapter = ActionAdapter.lab_task("hammer", pad_offsets_by_width_m=[[0,0,0,-.08], [.08,0,0,-.06]])
    if param in ("preview", "reach-preview") or execute_xyz:
        config_name = ("policy_reach_cube_ros_smoke.yaml" if param == "reach-preview" or reach_task
                       else "policy_push_cube_ros_smoke.yaml")
        config = Path(hardware.__file__).resolve().parents[1] / "configs" / config_name
        preview_adapter = hardware.load_preview_adapter(config)
        if execute_xyz:
            monkeypatch.setattr(hardware.ipc, "XYZ_SOCKET", tmp_path / "panda-action-xyz.sock")
            local_requests = deque()
            local_replies = deque()
            channel = Mock()
            client = Mock()

            def receive(_):
                try:
                    return local_requests.popleft()
                except IndexError:
                    raise BlockingIOError from None

            def send(data, address):
                channel.bind.assert_called_once_with(address)
                local_requests.append((data, None))

            channel.recvfrom.side_effect = receive
            channel.sendto.side_effect = lambda data, address: local_replies.append((address, data))
            client.sendto.side_effect = send
            client.send.side_effect = lambda data: local_requests.append((data, client.bind.call_args.args[0]))

            def reply(_):
                address, data = wait(lambda: local_replies.popleft() if local_replies else None)
                assert address == client.bind.call_args.args[0]
                return data

            client.recv.side_effect = reply
            connection = Mock()
            connection.__enter__ = Mock(return_value=client)
            connection.__exit__ = Mock(return_value=False)
            monkeypatch.setattr(hardware.ipc, "socket", SimpleNamespace(
                AF_UNIX=object(), SOCK_DGRAM=object(), socket=Mock(side_effect=[channel] + [connection] * 6),
            ))

    def serve():
        try:
            run_controller(ros, str, object, lambda ok, message: SimpleNamespace(success=ok, message=message),
                           sdk, robot, limits, state_only=param in ("state-only", "robotiq", "preview", "reach-preview", "hammer-preview") or execute_xyz,
                           robotiq_message_type=SimpleNamespace if param in ("robotiq", "hammer-preview") or task_mode else None,
                           preview_adapter=preview_adapter, execute_xyz=execute_xyz,
                           robotiq_output_type=SimpleNamespace if task_mode else None, **reset_options)
        except Exception as exc:
            errors.append(exc)
    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    try:
        initial = wait(lambda: matching(ros, STATE, lambda state:
                                        state.valid and state.measurement.cartesian_velocity_base is not None))
        first = next(decode(text) for topic, text in ros.messages if topic == STATE)
        assert first.valid and first.measurement.cartesian_velocity_base is None
        assert initial.controller_status == "disarmed"
        assert initial.measurement.robot_mode == "Idle"
        assert initial.measurement.gripper_width_m is None
        assert robot.moves == []
        yield ros, robot, initial
    finally:
        ros.closed = True
        if hasattr(ros, "shutdown"):
            ros.shutdown()
        thread.join(timeout=2)
        assert not thread.is_alive()
        assert not errors


def arm(ros):
    assert ros.services[ARM](None).success
    def armed_state():
        state = matching(ros, STATE, lambda state: True)
        return state if state is not None and state.controller_status == "armed" else None
    return wait(armed_state)


def receipt(ros, command, status=None):
    value = wait(lambda: matching(ros, RECEIPT, lambda receipt: receipt.command_sequence == command.sequence
                                  and (status is None or receipt.accepted is status)))
    assert isinstance(value, CommandReceipt)
    assert value.motion_completion == "not_reported"
    return value


def result(ros, command):
    value = wait(lambda: matching(ros, RESULT, lambda result: result.command_sequence == command.sequence))
    assert isinstance(value, MotionResult)
    assert value.session_id == command.session_id
    return value


def publish(ros, command):
    ros.subscribers[COMMAND](SimpleNamespace(data=encode(command)))


def test_fake_ros_persistent_connection_and_separate_completion(setup):
    ros, robot, initial = setup
    pre_arm = time.time_ns()
    disarmed = RobotCommand(initial.session_id, pre_arm, pre_arm, 1_000_000_000, (0.251, 0.125, 0.5), (0, 0, 0, 1))
    publish(ros, disarmed)
    assert receipt(ros, disarmed).reason == "controller_disarmed"
    for target in ((0.251, 0.125, 0.5), (0.25, 0.125, 0.5)):
        arm(ros)
        if not robot.moves:
            stale = RobotCommand(initial.session_id, pre_arm + 1, pre_arm, 1_000_000_000,
                                 (0.251, 0.125, 0.5), (0, 0, 0, 1))
            publish(ros, stale)
            assert receipt(ros, stale).reason == "command_predates_arm"
        robot.hold = True
        command = send_target(ros, str, target)
        assert receipt(ros, command, status=True).controller_status == "moving"
        assert not any(topic == RESULT and decode(text).command_sequence == command.sequence
                       for topic, text in ros.messages)
        publish(ros, command)
        assert receipt(ros, command, status=False).reason == "controller_moving"
        robot.hold = False
        completion = result(ros, command)
        assert completion.status == "completed" and completion.final_error_m == pytest.approx(0)
        wait(lambda: matching(ros, STATE, lambda state: state.controller_status == "disarmed"
                              and state.measurement is not None and state.measurement.ee_position_base_m == target))
    assert len(robot.moves) == 2 and robot.stops == 0


@pytest.mark.parametrize("event", ["stop", "contact", "shutdown"])
def test_fake_ros_stop_fault_and_shutdown_cancel_one_motion(setup, event):
    ros, robot, _ = setup
    robot.hold = True
    arm(ros)
    command = send_target(ros, str, (0.251, 0.125, 0.5))
    assert receipt(ros, command, status=True).accepted
    if event == "stop":
        assert ros.services[STOP](None).success
    elif event == "shutdown":
        ros.shutdown()
    else:
        robot.contact = True
    final = result(ros, command)
    assert final.status == ("failed" if event == "contact" else "stopped")
    assert len(robot.moves) == robot.stops == 1
    if event != "shutdown":
        assert not ros.services[ARM](None).success


def test_loopback_only_hardware_transport():
    env = {"ROS_MASTER_URI": "http://127.0.0.1:11331", "ROS_IP": "127.0.0.1"}
    check_ros_transport(env)
    with pytest.raises(ValueError, match="loopback"):
        check_ros_transport(dict(env, ROS_IP="invalid"))
    with pytest.raises(ValueError, match="loopback"):
        check_ros_transport(dict(env, ROS_HOSTNAME="localhost"))
    network = {"ROS_MASTER_URI": "http://192.0.2.10:11331", "ROS_IP": "192.0.2.10"}
    check_ros_transport(network, networked=True)
    with pytest.raises(ValueError, match="loopback"):
        check_ros_transport(network)


@pytest.mark.parametrize("setup", ["state-only"], indirect=True)
def test_network_state_only_registers_no_motion_interfaces(setup):
    ros, robot, initial = setup
    wait(lambda: matching(ros, STATE, lambda state: state.sequence > initial.sequence and state.valid))
    assert ros.publishers == [STATE] and not ros.services and not ros.subscriptions
    assert not robot.moves and robot.stops == 0


@pytest.mark.parametrize("setup", ["robotiq"], indirect=True)
def test_robotiq_feedback_estimates_width_and_expires_independently(setup):
    ros, robot, latest = setup
    assert ros.publishers == [STATE] and ros.subscriptions == [ROBOTIQ_INPUT] and not ros.services
    registers = dict(gACT=1, gGTO=1, gSTA=3, gOBJ=3, gFLT=0, gPR=0, gPO=116, gCU=0)
    callback = ros.subscribers[ROBOTIQ_INPUT]

    def wait_width(width):
        nonlocal latest
        latest = wait(lambda: matching(ros, STATE, lambda state: state.sequence > latest.sequence
                                       and state.valid and state.measurement.gripper_width_m == width))
        assert latest.controller_status == "disarmed" and latest.fault_reason is None

    for position, width in ((3, 0.08), (116, 0.04), (0, 0.08), (255, 0.0)):
        callback(SimpleNamespace(**dict(registers, gPO=position)))
        wait_width(width)

    for invalid in ({"gFLT": 14}, {"gACT": 0}, {"gSTA": 1}, {"gPO": -1}):
        callback(SimpleNamespace(**registers))
        wait_width(0.04)
        callback(SimpleNamespace(**dict(registers, **invalid)))
        wait_width(None)

    callback(SimpleNamespace(**registers))
    wait_width(0.04)
    wait_width(0.04)  # Multiple robot samples can use the same fresh gripper feedback.
    wait_width(None)  # The gripper stopped publishing while robot samples continued.
    assert not robot.moves and robot.stops == 0


@pytest.mark.parametrize("setup", ["preview"], indirect=True)
def test_two_host_action_preview_uses_reader_state_and_cumulative_tcp(setup, tmp_path):
    ros, robot, _ = setup
    assert set(ros.publishers) == {STATE, ACTION_PREVIEW_RESULT_TOPIC}
    assert ros.subscriptions == [ACTION_PREVIEW_TOPIC] and not ros.services
    with LatestStateWriter(tmp_path, topic=STATE) as reader:
        sub = ros.Subscriber(STATE, str, lambda msg: reader.receive(msg.data), queue_size=1)
        try:
            wait(lambda: read_snapshot(tmp_path)["controller_state"])
            first = send_action_preview(ros, str, tmp_path, action=[0.4, 0, 0, 0])
            assert first["preview_accepted"] and first["execution_disabled"], first
            assert first["delta_policy_world_m"] == pytest.approx([0.002, 0, 0])
            assert first["candidate_ee_target_base_m"] == pytest.approx([0.25, 0.123, 0.5])
            assert first["candidate_target_base_m"] == pytest.approx([0.25, 0.123, 0.401])
            assert first["candidate_robotiq_rpr"] == 128
            wait(lambda: read_snapshot(tmp_path)["controller_state"]["sequence"] > first["state_sequence"] or None)
            second = send_action_preview(ros, str, tmp_path, action=[0.4, 0, 0, 1])
            assert second["preview_accepted"] and second["execution_disabled"], second
            assert second["candidate_ee_target_base_m"] == pytest.approx([0.25, 0.121, 0.5])
            assert second["candidate_robotiq_rpr"] == 255
        finally:
            sub.unregister()
    assert not robot.moves and robot.stops == 0
    assert not {COMMAND, ARM, STOP, ROBOTIQ_OUTPUT}.intersection(ros.publishers + ros.subscriptions)


@pytest.mark.parametrize("setup", ["preview"], indirect=True)
def test_action_preview_rejects_wrong_session_old_state_invalid_action_and_step_limit(setup, monkeypatch):
    ros, robot, initial = setup

    def request(session, sequence, action):
        request_id = f"{len(ros.messages):032x}"
        wire = encode(ActionPreview(session, sequence, request_id, action))
        ros.subscribers[ACTION_PREVIEW_TOPIC](SimpleNamespace(data=wire))
        return wait(lambda: next((row for topic, value in reversed(ros.messages)
                                  if topic == ACTION_PREVIEW_RESULT_TOPIC
                                  for row in [json.loads(value)] if row["request_id"] == request_id), None))

    session = initial.session_id
    assert request("retired", initial.sequence, [0] * 4)["rejection_reason"] == "controller_session_mismatch"
    assert request(session, initial.sequence, [2, 0, 0, 0])["rejection_reason"] == \
        "expected a finite action of shape (4,) within [-1, 1]"
    assert request(session, initial.sequence, [0] * 4)["rejection_reason"] == "duplicate_or_old_preview"
    monkeypatch.setattr(motion_controller, "ACTION_PREVIEW_TTL_NS", 0)
    state = matching(ros, STATE, lambda state: state.valid)
    expired = request(session, state.sequence, [0] * 4)
    assert expired["rejection_reason"] == "expired_or_unknown_preview_state"
    monkeypatch.setattr(motion_controller, "ACTION_PREVIEW_TTL_NS", ACTION_PREVIEW_TTL_NS)
    for _ in range(4):
        state = wait(lambda: matching(ros, STATE, lambda value: value.sequence > state.sequence))
        assert request(session, state.sequence, [0.9, 0, 0, 0])["preview_accepted"]
    state = wait(lambda: matching(ros, STATE, lambda value: value.sequence > state.sequence))
    preview = request(session, state.sequence, [0.9, 0, 0, 0])
    assert not preview["preview_accepted"] and preview["execution_disabled"]
    assert "step limit" in preview["rejection_reason"]
    assert preview["candidate_ee_target_base_m"] == pytest.approx([0.25, 0.1025, 0.5])
    assert not robot.moves and robot.stops == 0


def xyz_access(flag):
    assert hardware.main(["xyz-access", flag]) == 0


def publish_action_request(ros, request):
    ros.subscribers[ACTION_PREVIEW_TOPIC](SimpleNamespace(data=encode(request)))
    return wait(lambda: next((row for topic, value in reversed(ros.messages) if topic == ACTION_PREVIEW_RESULT_TOPIC
                              for row in [json.loads(value)] if row["request_id"] == request.request_id), None))


@pytest.mark.parametrize(("setup", "selected"), [("reach-preview", REACH_TASK), ("preview", PUSH_TASK)], indirect=["setup"])
def test_preview_only_accepts_matching_policy_task_before_scaling(setup, selected):
    ros, robot, initial = setup
    reach = selected == REACH_TASK
    action = [0, 1.0 if reach else 0.5, 0, 0]
    request = ActionPreview(initial.session_id, initial.sequence, uuid.uuid4().hex, action)
    other = PUSH_TASK if selected == REACH_TASK else REACH_TASK
    for label in ((None, other) if selected == REACH_TASK else (other,)):
        rejected = publish_action_request(ros, replace(request, policy_task=label, request_id=uuid.uuid4().hex))
        assert rejected["rejection_reason"] == "policy_task_mismatch"
        assert "delta_policy_world_m" not in rejected
    preview = publish_action_request(ros, replace(request, policy_task=selected))
    assert preview["preview_accepted"] and preview["execution_disabled"]
    assert preview["candidate_robotiq_rpr"] == 128
    if reach:
        assert preview["policy_hz"] == 8 and not preview["target_rate_limited"]
        assert preview["delta_policy_world_m"] == pytest.approx([0, 0.1, 0])
        assert preview["candidate_ee_target_base_m"][0] == pytest.approx(0.35)
    else:
        assert preview["delta_policy_world_m"] == pytest.approx([0, 0.0025, 0])
    assert not robot.moves and not ros.services


@pytest.mark.parametrize("setup", ["reach-preview"], indirect=True)
def test_reach_live_log_preview_preserves_policy_label(setup, tmp_path, monkeypatch):
    ros, robot, _ = setup
    with LatestStateWriter(tmp_path, topic=STATE) as writer:
        sub = ros.Subscriber(STATE, str, lambda msg: writer.receive(msg.data), queue_size=1)

        def wait_for_policy(*_args, **_kwargs):
            snapshot = read_snapshot(tmp_path)
            controller = snapshot["controller_state"]
            return {"task": REACH_TASK, "action": [0, 0.1, 0, -1],
                    "robot_state": {"status": "ok", "reader_session_id": snapshot["session_id"],
                                    "controller_session_id": controller["session_id"],
                                    "controller_sequence": controller["sequence"]}}

        monkeypatch.setattr(ros_state_reader, "wait_for_policy_action", wait_for_policy)
        try:
            wait(lambda: read_snapshot(tmp_path)["controller_state"])
            preview = send_action_preview(ros, str, tmp_path, live_log=tmp_path / "live_results.jsonl")
            assert preview["preview_accepted"] and preview["execution_disabled"]
            assert preview["policy_task"] == REACH_TASK and preview["candidate_robotiq_rpr"] == 0
        finally:
            sub.unregister()
    assert not robot.moves


@pytest.mark.parametrize("action", [(0.08, 0.06, 0.02, 0), (0.08, -0.06, 0.02, 0)])
def test_reach_submission_uses_latest_tcp_and_preserves_observation_checks(action):
    pitch = 0.001
    adapter, controller, associated = reach_submission_fixture(pitch=pitch)
    request = ActionPreview(controller.session_id, 2, uuid.uuid4().hex, action,
                            execute_xyz=True, task=True, policy_task=REACH_TASK)
    anchor_ns = time.monotonic_ns() - 115_000_000
    recent = [(request.state_sequence, anchor_ns, associated)]
    def submit(action_request=request, measurements=recent, arm_sequence=1):
        return hardware.submit_xyz_action(controller, adapter, action_request, measurements, arm_sequence,
                                          lambda: False)

    reply, _ = submit()
    assert reply["rejection_reason"] == "local_xyz_authorization_required"
    controller.status = "armed"
    controller.arm_until_ns = time.monotonic_ns() + 1_000_000_000
    reply, _ = submit(replace(request, policy_task=PUSH_TASK))
    assert reply["rejection_reason"] == "policy_task_mismatch"
    expired = [(request.state_sequence, anchor_ns - hardware.XYZ_HEARTBEAT_TIMEOUT_NS, associated)]
    reply, _ = submit(measurements=expired)
    assert reply["rejection_reason"] == "expired_or_unknown_xyz_state"
    reply, _ = submit(arm_sequence=2)
    assert reply["rejection_reason"] == "xyz_action_must_follow_local_authorization"
    controller.submit.assert_not_called()

    reply, candidate = submit()
    assert reply["accepted"] and not reply["target_rate_limited"] and reply["arm_submitted"]
    assert reply["observation_tcp_world_m"] == pytest.approx((0.03720713, 0.58378154, 0.10878079))
    measured = (0.03720713, 0.58438154, 0.10938079)
    assert reply["submission_tcp_world_m"] == pytest.approx(measured)
    assert reply["commanded_tcp_world_m"] == pytest.approx(
        (0.0373, 0.5845 - 0.099 * math.sin(pitch), 0.2085 - 0.099 * math.cos(pitch)))
    assert reply["requested_xyz_m"] == pytest.approx(tuple(value * 0.1 for value in action[:3]))
    expected = np.asarray(measured) + np.asarray(action[:3]) * 0.1
    assert reply["target_tcp_world_m"] == pytest.approx(expected)
    assert candidate.accumulated_target_world_m == pytest.approx(expected)
    command = decode(controller.submit.call_args.args[0])
    assert command.sequence == request.state_sequence and command.timestamp_ns == associated.timestamp_ns
    assert controller.submit.call_args.kwargs["expires_ns"] == anchor_ns + hardware.XYZ_HEARTBEAT_TIMEOUT_NS
    assert command.target_ee_position_base_m == pytest.approx(
        (expected[1] - 0.16 + 0.099 * math.sin(pitch), -expected[0], expected[2] + 0.099 * math.cos(pitch)))
    measured_ee = controller.measurement.ee_position_base_m
    commanded_ee = (0.4245, -0.0373, 0.2085)
    target_ee = command.target_ee_position_base_m
    assert reply["submitted_target_delta_base_m"] == pytest.approx(np.subtract(target_ee, commanded_ee))
    assert reply["commanded_to_target_ee_m"] == pytest.approx(math.dist(commanded_ee, target_ee))
    assert reply["measured_to_commanded_ee_m"] == pytest.approx(math.dist(measured_ee, commanded_ee))
    assert reply["measured_to_target_ee_m"] == pytest.approx(math.dist(measured_ee, target_ee))
    assert reply["actual_ee_speed_m_s"] == 0
    assert not reply["target_limit_reasons"]


@pytest.mark.parametrize("pending", [False, True])
def test_reach_zero_xyz_targets_measured_tcp_even_with_pending_motion(pending):
    adapter, controller, associated = reach_submission_fixture()
    controller.status = "moving"
    latest_measured = controller.measurement.ee_position_base_m
    controller.submitted_target_ee_base_m = (
        (latest_measured[0] + 0.008, *latest_measured[1:]) if pending else latest_measured
    )
    request = ActionPreview(controller.session_id, 2, uuid.uuid4().hex, [0, 0, 0, 1],
                            execute_xyz=True, task=True, policy_task=REACH_TASK)
    recent = [(request.state_sequence, time.monotonic_ns(), associated)]
    reply, candidate = hardware.submit_xyz_action(controller, adapter, request, recent, 1, lambda: False)
    assert reply["accepted"] and reply["arm_submitted"] == pending
    assert controller.submit.call_args.kwargs["advance"] == pending
    assert reply["target_ee_position_base_m"] == pytest.approx(latest_measured)
    assert candidate.candidate_robotiq_rpr == 255


@pytest.mark.parametrize("setup", ["xyz"], indirect=True)
def test_xyz_uses_local_authorization_new_action_and_separate_executed_targets(setup):
    ros, robot, initial = setup
    ros.Publisher(ACTION_PREVIEW_TOPIC, str, queue_size=1)
    preview = ActionPreview(initial.session_id, initial.sequence, uuid.uuid4().hex, [0, 1, 0, 1])
    assert publish_action_request(ros, preview)["preview_accepted"]
    unarmed = replace(preview, request_id=uuid.uuid4().hex, execute_xyz=True)
    assert publish_action_request(ros, unarmed)["rejection_reason"] == "local_xyz_authorization_required"
    assert not robot.moves and not ros.services
    assert not {COMMAND, ARM, STOP, ROBOTIQ_OUTPUT}.intersection(ros.publishers + ros.subscriptions)

    def authorize_from(x):
        robot.x = x
        before = wait(lambda: matching(ros, STATE, lambda state: state.valid and state.controller_status == "disarmed"
                                       and state.measurement.ee_position_base_m[0] == x
                                       and state.measurement.cartesian_velocity_base == (0,) * 6))
        xyz_access("--authorize-xyz")
        return wait(lambda: matching(ros, STATE, lambda state: state.controller_status == "armed" and state.valid
                                     and state.sequence > before.sequence))

    fresh = authorize_from(0.251)
    old = replace(unarmed, request_id=uuid.uuid4().hex)
    assert publish_action_request(ros, old)["rejection_reason"] == "xyz_action_must_follow_local_authorization"
    valid = ActionPreview(fresh.session_id, fresh.sequence, uuid.uuid4().hex, [0, 0.4, 0, 1], execute_xyz=True)
    receipt = publish_action_request(ros, valid)
    assert receipt["xyz_receipt"] and receipt["accepted"] and receipt["gripper_execution_disabled"], receipt
    assert receipt["target_ee_position_base_m"] == pytest.approx((0.253, 0.125, 0.5))
    wait(lambda: matching(ros, RESULT, lambda result: result.status == "completed" and
                          result.command_sequence == valid.state_sequence))
    disarmed = wait(lambda: matching(ros, STATE, lambda state: state.controller_status == "disarmed"
                    and state.sequence > valid.state_sequence))
    not_authorized = replace(valid, state_sequence=disarmed.sequence, request_id=uuid.uuid4().hex)
    assert publish_action_request(ros, not_authorized)["rejection_reason"] == "local_xyz_authorization_required"

    fresh = authorize_from(0.2534)
    next_action = replace(valid, state_sequence=fresh.sequence, request_id=uuid.uuid4().hex)
    receipt = publish_action_request(ros, next_action)
    assert receipt["accepted"], receipt
    assert receipt["target_ee_position_base_m"] == pytest.approx((0.255, 0.125, 0.5))
    wait(lambda: matching(ros, RESULT, lambda result: result.status == "completed" and
                          result.command_sequence == next_action.state_sequence))
    assert len(robot.moves) == 2 and not robot.stops


@pytest.mark.parametrize("setup", ["xyz"], indirect=True)
@pytest.mark.parametrize("end", ["local_stop", "disconnect", "silence"])
def test_xyz_stale_state_refused_and_motion_stops_on_cancel_or_sender_loss(setup, monkeypatch, end):
    ros, robot, _ = setup
    pub = ros.Publisher(ACTION_PREVIEW_TOPIC, str, queue_size=1)
    xyz_access("--authorize-xyz")
    fresh = wait(lambda: matching(ros, STATE, lambda state: state.valid and state.controller_status == "armed"))
    request = ActionPreview(fresh.session_id, fresh.sequence, uuid.uuid4().hex, [0, 0.4, 0, 1], execute_xyz=True)
    monkeypatch.setattr(motion_controller, "ACTION_PREVIEW_TTL_NS", 0)
    assert publish_action_request(ros, request)["rejection_reason"] == "expired_or_unknown_xyz_state"
    assert not robot.moves
    monkeypatch.setattr(motion_controller, "ACTION_PREVIEW_TTL_NS", ACTION_PREVIEW_TTL_NS)
    robot.hold = True
    request = replace(request, request_id=uuid.uuid4().hex)
    assert publish_action_request(ros, request)["accepted"]
    if end == "local_stop":
        xyz_access("--stop")
    elif end == "disconnect":
        ros.publishers.remove(ACTION_PREVIEW_TOPIC)
    else:
        monkeypatch.setattr(hardware, "XYZ_HEARTBEAT_TIMEOUT_NS", 100_000_000)
        for _ in range(5):
            pub.publish(encode(request))
            time.sleep(0.03)
        assert robot.stops == 0 and len(robot.moves) == 1
    result = wait(lambda: matching(ros, RESULT, lambda result: result.command_sequence == fresh.sequence))
    assert result.status == ("stopped" if end == "local_stop" else "failed")
    assert result.reason == ("stop_requested" if end == "local_stop" else "xyz_action_sender_disconnected")
    assert robot.stops == 1 and len(robot.moves) == 1


@pytest.mark.parametrize(("sdk_error", "reason", "status"), [
    (None, "backend_motion_active", "disarmed"),
    (RuntimeError("Franky failed"), "backend_motion_check_failed", "fault"),
])
def test_task_idle_sample_does_not_override_native_motion_status(sdk_error, reason, status):
    robot = FakeRobot()
    robot.poll_motion = Mock(return_value=False, side_effect=sdk_error)
    limits = SimpleNamespace(tcp_workspace=None, contains=lambda _: True, state_age_ns=100_000_000, max_speed=0.005)
    controller = hardware.Controller(None, robot, limits, Mock(), stop_gripper=lambda: (None, None))
    controller.read()
    controller.read()
    assert controller.measurement.robot_mode == "Idle"
    assert controller.arm() == reason
    assert controller.status == status
    robot.poll_motion.assert_called_once_with()
    assert not robot.moves and not robot.controlled_stops


@pytest.mark.parametrize(("measured_x", "command_offset", "target_x", "reason"), [
    (0.25, 0.0, 0.28125, None),
    (0.25, 0.0, float(np.nextafter(0.28125, 1.0)), None),
    (0.26, 0.0, 0.29, None),
    (0.25, -0.005, 0.279, None),
    (0.25, 0.0, 0.35, None),
    (0.25, 0.0, 1.01, "target_outside_workspace"),
    (0.25, -0.02, .99, "measured or commanded segment is outside the approved workspace"),
])
def test_reach_first_target_checks_workspace_without_distance_budget(
        tmp_path, measured_x, command_offset, target_x, reason):
    config = tmp_path / "synthetic_limits.json"
    config.write_text(json.dumps({
        "workspace_min_base_m": [0, 0, 0], "workspace_max_base_m": [1, 1, 1], "position_limits": equal_positions(0.03125),
        "existing_uniform_torque_threshold_nm": 1, "existing_uniform_force_threshold_n": 1,
        "approved_dynamics": {"max_speed_m_s": 0.010, "max_acceleration_m_s2": 0.025, "max_jerk_m_s3": 0.25},
    }))
    limits = Limits.load(config, require_approved_dynamics=True)
    robot, sdk = FakeRobot(), Mock()
    controller = hardware.Controller(sdk, robot, limits, Mock(), stop_gripper=lambda: (None, None))
    controller.read()
    controller.read()
    assert controller.arm() is None
    robot.x, robot.commanded_offset = measured_x, command_offset
    controller.read()
    controller.read()
    command = RobotCommand(controller.session_id, 1, controller.measurement.timestamp_ns,
                           hardware.COMMAND_TTL_NS, (target_x, 0.125, 0.5), (0, 0, 0, 1))
    result = controller.submit(encode(command), lambda: False, policy_task=REACH_TASK)
    assert result.reason == reason
    assert result.accepted == (reason is None)
    if result.accepted:
        assert len(robot.moves) == 1
        sdk.RelativeDynamicsFactor.assert_called_once_with(*limits.dynamics_factors)
        assert sdk.CartesianMotion.call_args.kwargs["return_when_finished"] is False
    else:
        assert not robot.moves


@pytest.mark.parametrize(("setup", "end"), [
    ("task", "budget"), ("task", "local_stop"), ("task", "stale_actions"), ("task", "gripper_fault"),
    ("task", "unconfirmed_stop"), ("task", "sdk_refusal"),
    ("reach-task", "reach_local_stop"), ("reach-task", "reach_stale"),
    ("reach-task", "reach_contact"), ("reach-task", "reach_speed"), ("reach-task", "reach_tracking_gap"),
    ("reach-task", "reach_projected_segment"),
    ("reach-task", "reach_far_target"), ("reach-task", "target_outside_workspace"),
    ("reach-task", "final_hold"), ("reach-task", "final_reflex"),
], indirect=["setup"])
def test_task_updates_moving_arm_and_gripper_then_stops(setup, end, monkeypatch, caplog):
    ros, robot, initial = setup
    ros.get_name = lambda: "/synthetic_controller"
    ros.get_master = lambda: SimpleNamespace(getSystemState=lambda: (1, "", [[], [], []]))
    ros.Publisher(ACTION_PREVIEW_TOPIC, str, queue_size=1)
    ros.Publisher(ROBOTIQ_INPUT, SimpleNamespace, queue_size=1)
    feedback = dict(gACT=1, gGTO=1, gSTA=3, gOBJ=3, gFLT=0, gPR=30, gPO=30, gCU=0)
    stop_feedback = threading.Event()
    commands = []

    def grip(msg):
        command = msg.data
        commands.append((time.monotonic_ns(), command))
        feedback.update(gGTO=command.rGTO, gPR=command.rPR, gOBJ=0)

    def publish_feedback():
        while not stop_feedback.wait(0.01):
            ros.subscribers[ROBOTIQ_INPUT](SimpleNamespace(**feedback))

    sub = ros.Subscriber(ROBOTIQ_OUTPUT, SimpleNamespace, grip, queue_size=1)
    driver = threading.Thread(target=publish_feedback)
    driver.start()
    try:
        wait(lambda: matching(ros, STATE, lambda state: state.valid and state.measurement.gripper_width_m is not None))
        assert not robot.moves and not commands
        robot.hold = True  # Never reach the arm target before the next update.
        robot.joint_speed = 0.006
        robot.command_velocity = 1e-5
        if end == "unconfirmed_stop":
            monkeypatch.setattr(motion_controller, "STOP_WAIT_S", 0.4)
            allow_idle = threading.Event()
            read_state = FakeRobot.state.fget

            def read_without_post_finish_idle(self):
                sample = read_state(self)
                if self.finish_flags and self.finish_flags[-1] and self.target is None and not allow_idle.is_set():
                    sample.robot_mode.name = "Move"
                return sample

            monkeypatch.setattr(FakeRobot, "state", property(read_without_post_finish_idle))
        if end == "sdk_refusal":
            robot.move_error = RuntimeError("SDK refused the initial velocity")
        if end == "final_reflex":
            robot.finish_error = RuntimeError("libfranka: synthetic acceleration discontinuity")
        if end == "final_hold":
            robot.finishing_step = 0.00022
            robot.settle_speed = 0.00588999
        steps = "2" if end in ("budget", "unconfirmed_stop", "final_hold", "final_reflex") else "3"
        assert hardware.main(["xyz-access", "--authorize-task", steps, "20", "5"]) == 0
        armed = wait(lambda: matching(ros, STATE, lambda state: state.controller_status == "armed"
                                      and state.measurement.joint_velocities_rad_s[2] == 0.006))
        reach = end.startswith("reach_") or end in ("reach_far_target", "target_outside_workspace",
                                                     "final_hold", "final_reflex")
        first = ActionPreview(armed.session_id, armed.sequence, uuid.uuid4().hex, [0, 0.08 if reach else 1, 0, 0],
                              execute_xyz=True, task=True, policy_task=REACH_TASK if reach else None)
        first_receipt = publish_action_request(ros, first)
        if end == "sdk_refusal":
            assert not first_receipt["accepted"] and first_receipt["rejection_reason"] == "backend_apply_failed"
            assert not commands and robot.stops == 1 and not robot.controlled_stops
            fault = wait(lambda: matching(ros, STATE, lambda state: state.controller_status == "fault"))
            assert fault.fault_reason == "backend_apply_failed"
            return
        assert first_receipt["accepted"] and first_receipt["target_rate_limited"] == (not reach)
        assert first_receipt["motion_completion"] == "not_reported"
        increment = 0.005 / (math.sqrt(3) * 8)
        if reach:
            increment = 0.008
            measured = np.asarray(first_receipt["submission_tcp_world_m"])
            assert first_receipt["target_tcp_world_m"] == pytest.approx(measured + [0, increment, 0])
        else:
            assert first_receipt["requested_xyz_m"] == pytest.approx((0, 0.005, 0))
            assert first_receipt["target_limit_reasons"] == ["target_increment_budget"]
        assert first_receipt["submitted_target_delta_base_m"] == pytest.approx((increment, 0, 0))
        assert first_receipt["target_ee_position_base_m"][0] == pytest.approx(0.25 + increment)
        wait(lambda: commands or None)
        if end == "reach_stale":
            robot.commanded_offset = increment / 2  # Replace a target the planner is still pursuing.
        elif end == "reach_projected_segment":
            robot.commanded_offset = -0.004
        moving = wait(lambda: matching(ros, STATE, lambda state: state.controller_status == "moving"
                                      and state.measurement.robot_mode == "Move"))
        next_action = {
            "final_hold": [0, 0.08, 0, 1],
            "reach_far_target": [0, -0.25, 0, 1],
            "target_outside_workspace": [0, 0.15, 0, 1],
            "reach_projected_segment": [0, 0.09, 0, 1],
        }.get(end, [0.04, -0.05, 0, 1] if reach else [0, 1, 0, 1])
        second = replace(first, state_sequence=moving.sequence, request_id=uuid.uuid4().hex, action=next_action)
        receipt = publish_action_request(ros, second)
        last_receipt_ns = time.monotonic_ns()
        if end == "final_reflex":
            assert receipt["accepted"] and receipt["arm_submitted"]
            result = wait(lambda: matching(ros, RESULT, lambda row: row.command_sequence == second.state_sequence))
            assert result.status == "failed" and result.reason == "motion_supervision_failed"
            assert robot.finish_flags == [False, True] and not robot.controlled_stops and not robot.stops
            assert "synthetic acceleration discontinuity" in caplog.text and "'Reflex'" in caplog.text
            assert "cartesian_motion_generator_joint_acceleration_discontinuity" in caplog.text
            wait(lambda: matching(ros, STATE, lambda state: state.controller_status == "fault"))
            return
        if end == "reach_far_target":
            assert receipt["accepted"] and receipt["arm_submitted"]
            assert receipt["target_ee_position_base_m"][0] == pytest.approx(.225)
            result = wait(lambda: matching(ros, RESULT, lambda row: row.command_sequence == second.state_sequence))
            assert result.status == "failed" and result.reason == "motion_supervision_failed"
            assert len(robot.moves) == 2 and robot.stops == 1
            return
        if end in ("target_outside_workspace", "reach_projected_segment"):
            reason = ("measured or commanded segment is outside the approved workspace"
                      if end == "reach_projected_segment" else end)
            assert not receipt["accepted"] and not receipt["arm_submitted"] and receipt["rejection_reason"] == reason
            assert not receipt["target_rate_limited"]
            assert receipt["target_ee_position_base_m"] == pytest.approx((0.25 + 0.1 * next_action[1], 0.125, 0.5))
            if end == "reach_projected_segment":
                assert receipt["target_ee_position_base_m"][0] < 0.260
                assert receipt["commanded_to_target_ee_m"] + receipt["measured_to_commanded_ee_m"] < 0.020
            result = wait(lambda: matching(ros, RESULT, lambda row: row.command_sequence == first.state_sequence))
            assert result.status == "failed" and result.reason == "task_action_rejected"
            assert robot.stops == 1 and len(robot.moves) == 1 and robot.target is None
            return
        assert receipt["accepted"] and receipt["task_steps_remaining"] == int(steps) - 2
        assert 0 < receipt["action_update_hz"] <= 8
        if reach and end != "final_hold":
            target = receipt["target_tcp_world_m"]
            assert receipt["arm_submitted"] and target[1] < receipt["commanded_tcp_world_m"][1]
            assert target == pytest.approx(np.asarray(receipt["submission_tcp_world_m"]) + [0.004, -0.005, 0])
            assert math.dist(target, first_receipt["target_tcp_world_m"]) > 0.006
        elif end == "final_hold":
            assert receipt["arm_submitted"] and robot.moves[1] == robot.moves[0]
        else:
            assert receipt["tracking_error_m"] == pytest.approx(2 * increment)
            assert robot.moves[1][0] == pytest.approx(0.25 + 2 * increment)
        assert robot.online_updates == 1 and not robot.controlled_stops
        wait(lambda: len(commands) >= 2 or None)
        if end in ("local_stop", "reach_local_stop"):
            xyz_access("--stop")
            xyz_access("--stop")
        elif end == "gripper_fault":
            feedback["gFLT"] = 14
        elif end == "reach_contact":
            robot.contact = True
        elif end == "reach_speed":
            robot.x += 0.0008  # 16 mm/s over one 50 ms SDK tick exceeds the 10 mm/s fixture limit.
        elif end == "reach_tracking_gap":
            assert receipt["measured_to_target_ee_m"] < 0.020
            robot.commanded_offset = -0.021
        elif end in ("stale_actions", "reach_stale"):
            # Repeated packets cannot buy more task time or integrate a target again.
            for _ in range(6):
                ros.subscribers[ACTION_PREVIEW_TOPIC](SimpleNamespace(data=encode(second)))
                time.sleep(0.1)
        result = wait(lambda: matching(ros, RESULT, lambda row: row.command_sequence == second.state_sequence))
        if end == "final_hold":
            assert time.monotonic_ns() - last_receipt_ns >= hardware.XYZ_HEARTBEAT_TIMEOUT_NS
        assert not matching(ros, RESULT, lambda row: row.command_sequence == first.state_sequence)
        normal_end = end in ("budget", "final_hold")
        assert result.reason == dict(budget="task_step_limit", local_stop="stop_requested", final_hold="task_step_limit",
                                     reach_local_stop="stop_requested",
                                     reach_contact="motion_supervision_failed", reach_speed="motion_supervision_failed",
                                     reach_tracking_gap="tracking_error_limit",
                                     stale_actions="xyz_action_sender_disconnected",
                                     reach_stale="xyz_action_sender_disconnected",
                                     gripper_fault="robotiq_feedback_unavailable",
                                     unconfirmed_stop="controlled_stop_not_stationary")[end]
        assert result.status == ("stopped" if normal_end or end in ("local_stop", "reach_local_stop") else "failed")
        assert result.gripper_status == "stop_requested"
        assert [(c.rPR, c.rSP, c.rFR, c.rGTO) for _, c in commands] == [
            (128, 20, 5, 1), (255, 20, 5, 1), (255, 20, 5, 0),
        ]
        assert commands[1][0] - commands[0][0] >= hardware.GRIPPER_PERIOD_NS
        if normal_end or end == "unconfirmed_stop":
            assert robot.finish_flags == [False, True]
            assert not robot.controlled_stops and not robot.stops
        elif end in ("local_stop", "reach_local_stop"):
            assert robot.controlled_stops == 1 and not robot.stops
        else:
            assert not robot.controlled_stops and robot.stops == 1
        assert len(robot.moves) == 2
        assert robot.target is None
        if normal_end:
            terminal = wait(lambda: matching(ros, STATE, lambda state: state.controller_status == "disarmed"
                                             and state.sequence > moving.sequence))
            if end == "final_hold":
                assert terminal.measurement.joint_velocities_rad_s[2] == pytest.approx(0.00588999)
        elif end == "unconfirmed_stop":
            fault = wait(lambda: matching(ros, STATE, lambda state: state.controller_status == "fault"))
            allow_idle.set()
            assert hardware.main(["xyz-access", "--authorize-task", "2", "20", "5"]) == 0
            follow = wait(lambda: matching(ros, STATE, lambda state: state.sequence > fault.sequence and state.valid
                                           and state.measurement.robot_mode == "Idle"))
            assert follow.controller_status == "fault"
    finally:
        stop_feedback.set()
        driver.join(timeout=1)
        sub.unregister()


@pytest.fixture
def gripper_bus(monkeypatch):
    initial = dict(gACT=1, gGTO=1, gSTA=3, gOBJ=3, gFLT=0, gPR=10, gPO=10, gCU=0)
    bus = SimpleNamespace(before=[initial], after=[], initial=initial, now_ns=0)
    bus.publisher = SimpleNamespace(publish=Mock(), get_num_connections=lambda: 1, unregister=Mock())
    bus.subscriber = SimpleNamespace(get_num_connections=lambda: 1, unregister=Mock())
    bus.master = SimpleNamespace(getSystemState=Mock(return_value=(1, "", [[], [], []])))
    bus.ros = SimpleNamespace(
        resolve_name=lambda name: name, Subscriber=Mock(return_value=bus.subscriber),
        Publisher=Mock(return_value=bus.publisher), is_shutdown=lambda: False,
        get_name=lambda: "/manual_gripper_test", get_master=lambda: bus.master,
    )

    def sleep(seconds):
        bus.now_ns += round(seconds * 1e9)
        frames = bus.after if bus.publisher.publish.called else bus.before
        if frames:
            bus.ros.Subscriber.call_args.args[2](SimpleNamespace(**frames.pop(0)))

    clock = SimpleNamespace(monotonic_ns=lambda: bus.now_ns, monotonic=lambda: bus.now_ns / 1e9, sleep=sleep)
    monkeypatch.setattr(hardware, "time", clock)
    monkeypatch.setattr(gripper, "time", clock)
    monkeypatch.setattr(franky_readonly, "time", clock)
    return bus


@pytest.mark.parametrize(("setup", "restore_outcome"), [
    ("reset", "complete"), ("reset", "contact"), ("reset", "abort"),
    ("dynamic-reset", "complete"), ("dynamic-reset", "contact"), ("dynamic-reset", "abort"),
    ("dynamic-reset", "collision"), ("dynamic-reset", "deviation"),
    ("reset", "interactive_transient"), ("reset", "interactive_timeout"),
    ("reset", "interactive_stale"), ("reset", "interactive_sdk_error"),
    ("dynamic-reset", "interactive_complete"), ("dynamic-reset", "interactive_drift"), ("reset", "interactive_decline"),
], indirect=["setup"])
def test_authorized_reset_stops_policy_returns_via_waypoint_and_restores_gripper(
        setup, tmp_path, caplog, capsys, monkeypatch, restore_outcome):
    ros, robot, initial = setup
    ros.get_name = lambda: "/synthetic_controller"
    ros.get_master = lambda: SimpleNamespace(getSystemState=lambda: (1, "", [[], [], []]))
    ros.Publisher(ACTION_PREVIEW_TOPIC, str, queue_size=1)
    ros.Publisher(ROBOTIQ_INPUT, SimpleNamespace, queue_size=1)
    wrong_config = tmp_path / "different-reset.json"
    wrong_config.write_text(ros.reset_config.read_text() + "\n")
    assert hardware.main(["reset", "--authorize", "--config", str(wrong_config)]) == 0
    wait(lambda: "route digest mismatch" in caplog.text or None)
    assert not robot.moves

    feedback = dict(gACT=1, gGTO=1, gSTA=3, gOBJ=3, gFLT=0, gPR=30, gPO=30, gCU=0)
    shutdown = threading.Event()
    commands = []
    completes = restore_outcome in ("complete", "interactive_complete", "interactive_transient")
    high_velocity_samples = []
    if restore_outcome in ("interactive_transient", "interactive_timeout", "interactive_stale"):
        landed = threading.Event()
        finish = hardware.Controller._finish
        read_state = FakeRobot.state.fget

        def finish_waypoint(controller, status, *args, **kwargs):
            finish(controller, status, *args, **kwargs)
            if controller.resetting and status == "completed" and len(robot.moves) == 2:
                if restore_outcome == "interactive_stale":
                    robot.stale_clock = True
                    return
                if restore_outcome == "interactive_timeout":
                    controller.deadline_ns = time.monotonic_ns() + 150_000_000
                landed.set()

        def read_with_joint_velocity(self):
            sample = read_state(self)
            if landed.is_set() and len(self.moves) == 2:
                if len(high_velocity_samples) < 3 or restore_outcome == "interactive_timeout":
                    sample.dq[2] = 0.00588999
                    high_velocity_samples.append(len(self.moves))
            return sample

        monkeypatch.setattr(hardware.Controller, "_finish", finish_waypoint)
        monkeypatch.setattr(FakeRobot, "state", property(read_with_joint_velocity))
    elif restore_outcome == "interactive_sdk_error":
        poll_motion = robot.poll_motion

        def fail_first_reset_waypoint():
            if len(robot.moves) == 2:
                robot.target = None  # The failed SDK motion has already exited.
                raise RuntimeError("synthetic reset waypoint failure")
            return poll_motion()

        monkeypatch.setattr(robot, "poll_motion", fail_first_reset_waypoint)

    def grip(msg):
        command = msg.data
        commands.append((command.rGTO, command.rPR))
        feedback.update(gGTO=command.rGTO, gPR=command.rPR)
        if command.rGTO == 0:
            feedback["gOBJ"] = 3
        elif command.rPR == 10:
            feedback.update(gPO=10 if completes else 30, gOBJ=3 if completes else 1)
        else:
            feedback["gOBJ"] = 0  # Policy leaves an in-progress gripper command.

    def feedback_loop():
        while not shutdown.wait(0.01):
            ros.subscribers[ROBOTIQ_INPUT](SimpleNamespace(**feedback))

    sub = ros.Subscriber(ROBOTIQ_OUTPUT, SimpleNamespace, grip, queue_size=1)
    driver = threading.Thread(target=feedback_loop)
    driver.start()
    try:
        wait(lambda: matching(ros, STATE, lambda state: state.valid and state.measurement.gripper_width_m is not None))
        dynamic = hasattr(ros, "validator_mode")
        if dynamic:
            robot.x = 0.2502
            robot.commanded_offset = 0.0004
            capsys.readouterr()
            assert hardware.main(["reset", "--dry-run", "--config", str(ros.reset_config)]) == 0
            preview = json.loads(capsys.readouterr().out)
            assert preview["execution_disabled"] and preview["route_validated"]
            assert preview["start"]["measured_ee_base_m"] == pytest.approx((0.2502, 0.125, 0.5))
            assert preview["start"]["commanded_ee_base_m"] == pytest.approx((0.2506, 0.125, 0.5))
            assert preview["segments"][-1]["target_ee_position_base_m"] == [0.2524, 0.125, 0.5]
            assert not robot.moves and not commands
            robot.commanded_offset = 0.0
            if restore_outcome == "collision":
                ros.validator_mode.write_text("collision")
        robot.hold = True
        assert hardware.main(["xyz-access", "--authorize-task", "3", "20", "5"]) == 0
        armed = wait(lambda: matching(ros, STATE, lambda state: state.controller_status == "armed"))
        active = ActionPreview(initial.session_id, armed.sequence, uuid.uuid4().hex, [0, 1, 0, 0],
                               execute_xyz=True, task=True)
        assert publish_action_request(ros, active)["accepted"]
        wait(lambda: (1, 128) in commands or None)
        if restore_outcome.startswith("interactive_"):
            capsys.readouterr()

            def confirm(_):
                output = capsys.readouterr().out
                preview, end = json.JSONDecoder().raw_decode(output)
                assert preview["execution_disabled"] and preview["route_validated"] == dynamic
                assert preview["segments"][-1]["target_ee_position_base_m"] == [0.2524, 0.125, 0.5]
                assert ("Fixed route" in output[end:]) is not dynamic
                assert robot.target is None and len(robot.moves) == 1
                assert (0, 128) in commands and (1, 10) not in commands
                if restore_outcome == "interactive_drift":
                    robot.joint_position = 2.0
                return "cancel" if restore_outcome == "interactive_decline" else "reset"

            monkeypatch.setattr("builtins.input", confirm)
            fails = restore_outcome in ("interactive_timeout", "interactive_drift", "interactive_stale", "interactive_sdk_error")
            assert hardware.main(["reset", "--interactive"]) == int(fails)
            if restore_outcome in ("interactive_stale", "interactive_sdk_error"):
                stale = restore_outcome == "interactive_stale"
                reason = "no fresh robot measurement during reset" if stale else "motion_supervision_failed"
                assert reason in capsys.readouterr().err
                assert len(robot.moves) == 2 and (1, 10) not in commands
                expected_status = "stopped" if stale else "fault"
                assert matching(ros, STATE, lambda state: state.session_id != initial.session_id
                                and state.controller_status == expected_status)
                return
            if restore_outcome == "interactive_drift":
                assert "outside the validated reset route window" in capsys.readouterr().err
                assert len(robot.moves) == 1 and (1, 10) not in commands
                return
            if restore_outcome == "interactive_decline":
                assert len(robot.moves) == 1 and (1, 10) not in commands
                assert matching(ros, STATE, lambda state: state.controller_status == "stopped")
                return
            if restore_outcome == "interactive_timeout":
                assert "settling exceeded the motion deadline" in capsys.readouterr().err
                assert len(high_velocity_samples) >= 3 and len(robot.moves) == 2
                assert robot.target is None and (1, 10) not in commands
                assert matching(ros, STATE, lambda state: state.session_id != initial.session_id
                                and state.controller_status == "stopped")
                return
            assert json.loads(capsys.readouterr().out)["status"] == "disarmed"
        else:
            assert hardware.main(["reset", "--authorize", "--config", str(ros.reset_config)]) == 0
        if restore_outcome == "collision":
            wait(lambda: any("validator did not certify the complete route" in message for message in ros.warnings)
                 or None)
            assert len(robot.moves) == 1 and commands == [(1, 128), (0, 128)]
            assert matching(ros, STATE, lambda state: state.controller_status == "stopped")
            return
        if restore_outcome in ("abort", "deviation"):
            wait(lambda: len(robot.moves) == 2 or None)
            if restore_outcome == "abort":
                assert hardware.main(["xyz-access", "--stop"]) == 0
            else:
                robot.joint_position = 2.0
            wait(lambda: robot.stops == 1 and robot.target is None or None)
            assert len(robot.moves) == 2 and commands == [(1, 128), (0, 128)]
            return
        terminal_status = "disarmed" if completes else "fault"
        terminal = wait(lambda: matching(ros, STATE, lambda state:
                        state.session_id != initial.session_id and state.controller_status == terminal_status))
        stopped = matching(ros, RESULT, lambda result: result.session_id == initial.session_id)
        assert stopped.status == "stopped" and stopped.reason == "stop_requested"
        assert robot.controlled_stops == 1
        assert [move[0] for move in robot.moves[1:]] == pytest.approx([0.2524] if dynamic else [0.2512, 0.2524])
        assert commands[:3] == [(1, 128), (0, 128), (1, 10)]
        if completes:
            if restore_outcome == "interactive_transient":
                assert high_velocity_samples == [2, 2, 2]
            assert terminal.measurement.ee_position_base_m == pytest.approx((0.2524, 0.125, 0.5))
            assert terminal.measurement.gripper_width_m == pytest.approx((229 - 10) / 226 * 0.08)
            stale = replace(active, request_id=uuid.uuid4().hex, execute_xyz=False, task=False)
            assert publish_action_request(ros, stale)["rejection_reason"] == "controller_session_mismatch"
        else:
            assert terminal.fault_reason == "reset_gripper_unconfirmed"
            assert commands[-1] == (0, 10)
    finally:
        shutdown.set()
        driver.join(timeout=1)
        sub.unregister()


def test_manual_gripper_sends_once_and_confirms_position_from_fresh_feedback(gripper_bus):
    bus = gripper_bus
    bus.after = [bus.initial, dict(bus.initial, gPR=50, gPO=35, gOBJ=0), dict(bus.initial, gPR=50, gPO=48)]
    assert send_gripper(bus.ros, SimpleNamespace, SimpleNamespace, 50, 20, 5) == ("completed", 48)
    output = SimpleNamespace(rACT=1, rGTO=1, rATR=0, rPR=50, rSP=20, rFR=5)
    bus.publisher.publish.assert_called_once_with(output)
    bus.ros.Publisher.assert_called_once_with(ROBOTIQ_OUTPUT, SimpleNamespace, queue_size=1)
    assert bus.ros.Subscriber.call_args.args[:2] == (ROBOTIQ_INPUT, SimpleNamespace)
    assert not bus.after
    bus.subscriber.unregister.assert_called_once_with()
    bus.publisher.unregister.assert_called_once_with()


@pytest.mark.parametrize(("feedback", "reason"), [
    ({"gFLT": 14}, "gFLT=14"), ({"gACT": 0}, "gACT=0"), ({"gOBJ": 0}, "already moving"),
    ({"gPO": -1}, "input byte"), ({"_connection_header": {"latching": "1"}}, "live Robotiq feedback"),
])
def test_manual_gripper_refuses_unusable_feedback(gripper_bus, feedback, reason):
    bus = gripper_bus
    bus.before = [dict(bus.initial, **feedback)]
    with pytest.raises(RuntimeError, match=reason):
        send_gripper(bus.ros, SimpleNamespace, SimpleNamespace, 50, 20, 5)
    bus.publisher.publish.assert_not_called()


def test_manual_gripper_refuses_another_command_publisher(gripper_bus):
    bus = gripper_bus
    bus.master.getSystemState.return_value = (1, "", [[(ROBOTIQ_OUTPUT, ["/other_publisher"])], [], []])
    with pytest.raises(RuntimeError, match="another publisher"):
        send_gripper(bus.ros, SimpleNamespace, SimpleNamespace, 50, 20, 5)
    bus.publisher.publish.assert_not_called()


@pytest.mark.parametrize(("feedback", "reason"), [
    ({"gFLT": 14}, "gFLT=14"), ({"gPR": 50, "gPO": 30, "gOBJ": 2}, "contact.*gPO=30"),
    (None, "feedback became stale"),
])
def test_manual_gripper_reports_unconfirmed_motion_without_retry(gripper_bus, feedback, reason):
    bus = gripper_bus
    if feedback is not None:
        bus.after = [dict(bus.initial, **feedback)]
    with pytest.raises(RuntimeError, match=reason):
        send_gripper(bus.ros, SimpleNamespace, SimpleNamespace, 50, 20, 5)
    assert bus.publisher.publish.call_count == 1
    bus.subscriber.unregister.assert_called_once_with()
    bus.publisher.unregister.assert_called_once_with()


def test_manual_gripper_requires_encoder_agreement_even_when_echoed(gripper_bus, monkeypatch):
    bus = gripper_bus
    bus.after = [dict(bus.initial, gPR=50, gPO=39)]
    monkeypatch.setattr(gripper, "ROBOTIQ_MOVE_TIMEOUT_S", 0.1)
    with pytest.raises(RuntimeError, match="unconfirmed.*gPO=39"):
        send_gripper(bus.ros, SimpleNamespace, SimpleNamespace, 50, 20, 5)
    assert bus.publisher.publish.call_count == 1


def test_manual_gripper_cli_dry_run_and_explicit_execute_do_not_open_franky(monkeypatch, capsys):
    ros = SimpleNamespace(init_node=Mock())
    monkeypatch.setitem(sys.modules, "rospy", ros)
    monkeypatch.setitem(sys.modules, "robotiq_2f_gripper_control.msg", SimpleNamespace(
        Robotiq2FGripper_robot_input=dict, Robotiq2FGripper_robot_output=SimpleNamespace,
    ))
    connect = Mock()
    monkeypatch.setattr(hardware, "open_robot", connect)
    transport = Mock()
    monkeypatch.setattr(hardware, "check_ros_transport", transport)
    send = Mock(return_value=("completed", 48))
    monkeypatch.setattr(hardware, "send_gripper", send)
    argv = ["gripper", "--position", "50", "--speed", "20", "--force", "5"]
    assert hardware.main(argv) == 0
    assert "Dry run" in capsys.readouterr().out
    transport.assert_not_called()
    ros.init_node.assert_not_called()
    send.assert_not_called()
    with pytest.raises(SystemExit) as missing:
        hardware.main(argv[:-2] + ["--execute"])
    assert missing.value.code == 2
    with pytest.raises(SystemExit) as invalid:
        hardware.main([*argv[:-1], "256", "--execute"])
    assert invalid.value.code == 2
    assert hardware.main([*argv, "--execute"]) == 0
    transport.assert_called_once_with(networked=True)
    send.assert_called_once_with(ros, dict, SimpleNamespace, 50, 20, 5)
    assert "completed: rPR=50, gPO=48" in capsys.readouterr().out
    connect.assert_not_called()


def test_hardware_rejects_expired_and_outside_workspace_without_submitting(setup):
    ros, robot, initial = setup
    arm(ros)
    now = time.time_ns()
    expired = RobotCommand(initial.session_id, now, now - 2_000_000_000, 1_000_000_000,
                           (0.251, 0.125, 0.5), (0, 0, 0, 1))
    publish(ros, expired)
    assert receipt(ros, expired).reason == "expired_or_future_command"
    now = time.time_ns()
    outside = RobotCommand(initial.session_id, now, now, 1_000_000_000,
                           (1.01, 0.125, 0.5), (0, 0, 0, 1))
    publish(ros, outside)
    assert receipt(ros, outside).reason == "target_outside_workspace"
    assert receipt(ros, outside).controller_status == "disarmed"
    assert not robot.moves


def test_hardware_rejects_replayed_session_and_wrong_orientation(setup):
    ros, robot, initial = setup
    arm(ros)
    now = time.time_ns()
    old = RobotCommand("retired-session", now, now, 1_000_000_000,
                       (0.251, 0.125, 0.5), (0, 0, 0, 1))
    publish(ros, old)
    assert receipt(ros, old).reason == "session_mismatch"
    now = time.time_ns()
    rotate = RobotCommand(initial.session_id, now, now, 1_000_000_000,
                          (0.251, 0.125, 0.5), (0, 0, 1, 0))
    publish(ros, rotate)
    assert "must hold" in receipt(ros, rotate).reason
    assert not robot.moves


def test_combined_send_connects_before_one_arm_and_submits_once(setup):
    ros, robot, _ = setup

    def request_arm():
        assert STATE in ros.subscribers
        assert not robot.moves
        return ros.services[ARM](None)

    request = Mock(side_effect=request_arm)
    command = send_target(ros, str, (0.251, 0.125, 0.5), request_arm=request)
    request.assert_called_once_with()
    assert ros.subscriptions.count(STATE) == 1
    assert receipt(ros, command, status=True).accepted
    assert result(ros, command).status == "completed"
    assert len(robot.moves) == 1
    assert len(robot.state_threads) == 1
    assert threading.get_ident() not in robot.state_threads


def test_backend_error_is_logged_with_original_cause_and_fault_survives_recovery(setup, caplog):
    ros, robot, _ = setup
    caplog.set_level(logging.ERROR, logger="rosout.panda_hardware")
    arm(ros)
    robot.next_state_error = OSError("synthetic native read error")
    fault = wait(lambda: matching(
        ros, STATE, lambda state: state.controller_status == "fault" and state.valid,
    ))
    assert fault.fault_reason == "backend_state_failed"
    assert fault.measurement.robot_mode == "Idle"
    assert "Franky state read failed in controller status armed" in caplog.text
    assert "OSError: synthetic native read error" in caplog.text
    assert "Traceback" in caplog.text
    request = Mock()
    with pytest.raises(RuntimeError, match="fault: backend_state_failed"):
        send_target(ros, str, (0.251, 0.125, 0.5), request_arm=request)
    request.assert_not_called()
    assert not ros.services[ARM](None).success and not robot.moves


@pytest.mark.parametrize("setup", [200_000_000], indirect=True)
def test_arm_window_expires_without_automatic_rearm(setup, monkeypatch):
    ros, robot, _ = setup
    armed = arm(ros)
    wait(lambda: matching(ros, STATE, lambda state: state.sequence > armed.sequence
                          and state.controller_status == "disarmed"))
    monkeypatch.setattr(hardware, "SEND_WAIT_S", 0.15)
    with pytest.raises(RuntimeError, match="last status=disarmed"):
        send_target(ros, str, (0.251, 0.125, 0.5))
    assert not robot.moves


def test_combined_send_rejects_bad_target_before_arm(setup):
    ros, robot, _ = setup
    request = Mock()
    with pytest.raises(ValueError, match="finite number"):
        send_target(ros, str, (float("nan"), 0.125, 0.5), request_arm=request)
    request.assert_not_called()
    assert not robot.moves


def test_combined_send_reports_missing_state_without_arming(monkeypatch):
    ros = FakeRos()
    receive = Mock()
    ros.Subscriber(COMMAND, str, receive, queue_size=1)
    monkeypatch.setattr(hardware, "SEND_WAIT_S", 0.05)
    request = Mock()
    with pytest.raises(RuntimeError, match="no messages received on /panda_hardware/state"):
        send_target(ros, str, (0.251, 0.125, 0.5), request_arm=request)
    request.assert_not_called()
    receive.assert_not_called()
    assert STATE not in ros.subscribers


def test_joint_velocity_blocks_arm_and_submit_without_invalidating_state(setup):
    ros, robot, initial = setup
    robot.joint_speed = -0.006
    live = wait(lambda: matching(ros, STATE, lambda state: state.valid
                                and state.measurement.joint_velocities_rad_s[2] == -0.006))
    assert live.controller_status == "disarmed" and live.fault_reason is None
    assert ros.services[ARM](None).success
    warning = wait(lambda: ros.warnings[-1] if ros.warnings else None)
    assert "not_stationary (joint 3, |dq|=0.006" in warning
    robot.joint_speed = 0
    wait(lambda: matching(ros, STATE, lambda state: state.sequence > live.sequence and state.valid
                          and state.measurement.joint_velocities_rad_s[2] == 0))
    assert matching(ros, STATE, lambda state: True).controller_status == "disarmed"
    armed = arm(ros)
    robot.joint_speed = -0.006
    wait(lambda: matching(ros, STATE, lambda state: state.sequence > armed.sequence and state.valid
                          and state.measurement.joint_velocities_rad_s[2] == -0.006
                          and state.controller_status == "armed"))
    now = time.time_ns()
    command = RobotCommand(initial.session_id, now, now, 1_000_000_000,
                           (0.251, 0.125, 0.5), (0, 0, 0, 1))
    publish(ros, command)
    rejected = receipt(ros, command, status=False)
    assert rejected.reason.startswith("not_stationary") and rejected.controller_status == "disarmed"
    after = wait(lambda: matching(ros, STATE, lambda state: state.sequence > armed.sequence
                                  and state.controller_status == "disarmed"))
    assert after.valid and after.fault_reason is None
    assert not robot.moves and robot.stops == 0


def test_fresh_idle_completes_after_sdk_join_with_joint_velocity_noise(setup):
    ros, robot, _ = setup
    robot.settle_speed = 0.00588999
    arm(ros)
    command = send_target(ros, str, (0.251, 0.125, 0.5))
    assert receipt(ros, command, status=True).accepted
    assert result(ros, command).status == "completed"
    finished = wait(lambda: matching(ros, STATE, lambda state: state.valid and state.controller_status == "disarmed"
                                    and state.measurement.joint_velocities_rad_s[2] == 0.00588999))
    assert finished.measurement.robot_mode == "Idle" and finished.fault_reason is None
    assert len(robot.moves) == 1 and robot.stops == 0


def test_repeated_sdk_time_while_moving_stops_and_latches(setup):
    ros, robot, _ = setup
    robot.hold = True
    arm(ros)
    command = send_target(ros, str, (0.251, 0.125, 0.5))
    assert receipt(ros, command, status=True).accepted
    robot.stale_clock = True
    failed = result(ros, command)
    assert failed.status == "failed" and failed.reason == "invalid_or_stale_robot_state"
    assert robot.stops == 1 and not ros.services[ARM](None).success


def test_sdk_submit_error_stops_potential_motion_without_reporting_acceptance(setup, caplog):
    ros, robot, _ = setup
    robot.move_error = RuntimeError("synthetic SDK submit failure")
    arm(ros)
    command = send_target(ros, str, (0.251, 0.125, 0.5))
    denied = receipt(ros, command, status=False)
    assert denied.reason == "backend_apply_failed" and denied.controller_status == "fault"
    assert robot.stops == 1 and robot.target is None
    assert matching(ros, RESULT, lambda event: event.command_sequence == command.sequence) is None
    assert "synthetic SDK submit failure" in caplog.text


@pytest.mark.parametrize("changes", [
    {"target_ee_position_base_m": (float("nan"), 0, 0)},
    {"target_ee_quaternion_base_xyzw": (0, 0, 0, 0)},
    {"sequence": True}, {"valid_for_ns": 0}, {"frame_id": "policy_world"},
])
def test_protocol_rejects_malformed_command(changes):
    fields = dict(session_id="test", sequence=1, timestamp_ns=1, valid_for_ns=1,
                  target_ee_position_base_m=(0, 0, 0), target_ee_quaternion_base_xyzw=(0, 0, 0, 1))
    with pytest.raises(ValueError):
        RobotCommand(**dict(fields, **changes))


def test_protocol_rejects_ambiguous_envelope_and_invalid_state():
    with pytest.raises(ValueError, match="duplicate"):
        decode('{"schema_version":1,"schema_version":1}')
    with pytest.raises(ValueError, match="envelope"):
        decode('{"schema_version":2,"kind":"robot_state","payload":{}}')
    with pytest.raises(ValueError, match="valid measurement"):
        RobotState("test", 1, 1, "disarmed", True)


@pytest.mark.parametrize("mode", ["action-task", "action-xyz"])
def test_reach_execution_requires_explicit_dynamics_before_opening_robot(tmp_path, monkeypatch, capsys, mode):
    preview = Path(hardware.__file__).resolve().parents[1] / "configs/policy_reach_cube_ros_smoke.yaml"
    limits = tmp_path / "legacy.json"
    limits.write_text(json.dumps({
        "workspace_min_base_m": [0, 0, 0], "workspace_max_base_m": [1, 1, 1], "position_limits": equal_positions(0.02),
        "existing_uniform_torque_threshold_nm": 1, "existing_uniform_force_threshold_n": 1,
    }))
    connect = Mock()
    monkeypatch.setattr(hardware, "open_robot", connect)
    assert hardware.main(["serve", "--limits", str(limits), "--confirm-fci-and-collision-settings",
                          "--ros-mode", mode, "--action-preview-config", str(preview)]) == 1
    assert "Reach execution requires explicit approved_dynamics" in capsys.readouterr().err
    connect.assert_not_called()


@pytest.mark.parametrize(("mode", "feedback"), [("local", False), ("state-only", False), ("state-only", True)])
def test_launch_entry_uses_approved_limits_and_opens_one_connection(tmp_path, monkeypatch, mode, feedback):
    root = Path(hardware.__file__).resolve().parents[1]
    assert [path.name for path in (root / "launch").glob("*.launch")] == ["panda_hardware_controller.launch"]
    launch = ElementTree.parse(root / "launch/panda_hardware_controller.launch").getroot()
    assert launch.find("arg[@name='confirm_fci_and_collision_settings']").get("default") == "false"
    assert launch.find("arg[@name='ros_mode']").get("default") == "state-only"
    assert launch.find("arg[@name='robotiq_feedback']").get("default") == "false"
    assert launch.find("arg[@name='action_preview_config']").get("default") == ""
    assert launch.find("arg[@name='policy_hz']").get("default") == "8"
    assert launch.find("arg[@name='reset_config']").get("default") == ""
    node = launch.find("node")
    assert node.get("pkg") == ElementTree.parse(root / "package.xml").findtext("name")
    assert node.get("type") == Path(hardware.__file__).name and node.get("launch-prefix") == "/usr/bin/python3 -B"
    assert node.get("if") == "$(arg confirm_fci_and_collision_settings)"
    assert not node.get("respawn")

    ros = FakeRos()
    ros.init_node = Mock()
    monkeypatch.setitem(sys.modules, "rospy", ros)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=str))
    monkeypatch.setitem(sys.modules, "std_srvs.srv", SimpleNamespace(Trigger=object, TriggerResponse=object))
    message_type = SimpleNamespace if feedback else None
    if feedback:
        monkeypatch.setitem(sys.modules, "robotiq_2f_gripper_control.msg",
                            SimpleNamespace(Robotiq2FGripper_robot_input=message_type))
    monkeypatch.setattr(hardware, "check_ros_transport", Mock())
    load = Mock(return_value=object())
    monkeypatch.setattr(Limits, "load", load)
    connect = Mock(return_value=(object(), object()))
    run = Mock()
    monkeypatch.setattr(hardware, "open_robot", connect)
    monkeypatch.setattr(hardware, "run_controller", run)
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock-address")
    path = tmp_path / "approved limits.json"
    argv = ["serve", "--limits", str(path), "--reset-config", "", "__name:=panda_hardware_controller", "__log:=synthetic.log"]
    if mode == "local":
        argv += ["--ros-mode", "local"]
        assert hardware.main([*argv, "--confirm-fci-and-collision-settings",
                              "--action-preview-config", "synthetic.yaml"]) == 1
        connect.assert_not_called()
    with pytest.raises(SystemExit) as missing:
        hardware.main(argv)
    assert missing.value.code == 2
    connect.assert_not_called()
    if feedback:
        argv += ["--robotiq-feedback", "true"]
    else:
        monkeypatch.setitem(sys.modules, "robotiq_2f_gripper_control.msg", None)
        assert hardware.main([*argv, "--confirm-fci-and-collision-settings", "--robotiq-feedback", "true"]) == 1
        connect.assert_not_called()
    assert hardware.main([*argv, "--confirm-fci-and-collision-settings"]) == 0
    load.assert_called_once_with(path)
    connect.assert_called_once_with(load.return_value, "mock-address")
    hardware.check_ros_transport.assert_called_once_with(networked=mode == "state-only")
    run.assert_called_once_with(ros, str, object, object, *connect.return_value, load.return_value,
                                state_only=mode == "state-only", robotiq_message_type=message_type,
                                preview_adapter=None, execute_xyz=False, robotiq_output_type=None, policy_hz=8.0)
    ast.parse(Path(hardware.__file__).read_text(), feature_version=(3, 8))


def test_lab_reach_without_site_files(monkeypatch):
    from panda_deployment.action_adapter import ActionAdapter
    ros = FakeRos()
    ros.init_node = Mock()
    monkeypatch.setitem(sys.modules, "rospy", ros)
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=str))
    monkeypatch.setitem(sys.modules, "std_srvs.srv", SimpleNamespace(Trigger=object, TriggerResponse=object))
    monkeypatch.setitem(sys.modules, "robotiq_2f_gripper_control.msg",
                        SimpleNamespace(Robotiq2FGripper_robot_input=object, Robotiq2FGripper_robot_output=object))
    monkeypatch.setattr(hardware, "check_ros_transport", Mock())
    monkeypatch.setenv("PANDA_ROBOT_ADDRESS", "mock-address")
    connect = Mock(return_value=(object(), object()))
    run = Mock()
    monkeypatch.setattr(hardware, "open_robot", connect)
    monkeypatch.setattr(hardware, "run_controller", run)
    monkeypatch.setattr(hardware, "load_preview_adapter", Mock(side_effect=AssertionError))
    monkeypatch.setattr(Limits, "load", Mock(side_effect=AssertionError))
    args = ["serve", "--ros-mode", "action-task"]
    with pytest.raises(SystemExit):
        hardware.main(args)
    args.append("--confirm-fci-and-collision-settings")
    for extra in (["--ma20-profile", "baseline_a"], ["--ros-mode", "action-xyz"], ["--ros-mode", "state-only"]):
        with pytest.raises(SystemExit):
            hardware.main(args + extra)
    for extra in (["--policy-hz", "10"], ["--reset-config", "reset.json"],
                  ["--limits", "limits.json"]):
        assert hardware.main(args + extra) == 1
    connect.assert_not_called()
    assert hardware.main(args + ["--limits", "", "--action-preview-config", "", "--reset-config", ""]) == 0
    limits = connect.call_args.args[0]
    assert limits.configuration_path == "builtin://lab-v3/reach"
    assert limits.dynamics.factors == (.05,)*3
    assert limits.max_speed == .08 and limits.measured_ee_speed_warning_m_s == .04
    assert limits.planning_speed_warning is None
    assert limits.workspace_min == (.235, -.238, .089)
    assert limits.workspace_max == (.735, .162, .449)
    assert run.call_args.args[6] is limits
    adapter = run.call_args.kwargs["preview_adapter"]
    assert isinstance(adapter, ActionAdapter) and adapter.policy_task == hardware.LAB_REACH_TASK
    assert adapter.control.xyz_scale_m == .02 and run.call_args.kwargs["policy_hz"] == 8
    assert run.call_args.kwargs["robotiq_output_type"] is object

    # Optional diagnostic goal from a task YAML cannot replace the fixed dynamics.
    connect.reset_mock()
    monkeypatch.setattr(hardware, "load_preview_adapter", Mock(return_value=adapter))
    policy = args + ["--action-preview-config", "policy.yaml"]
    assert hardware.main(policy + ["--limits", "limits.json"]) == 1
    connect.assert_not_called()
    assert hardware.main(policy) == 0
    connect.assert_called_once_with(limits, "mock-address")

@pytest.mark.parametrize("setup", ["hammer-preview"], indirect=True)
def test_hammer_preview_through_reader_and_state_only_controller(setup, tmp_path, monkeypatch):
    from panda_deployment.lab_tasks import LAB_POLICY_IDS

    ros, robot, _ = setup
    log = tmp_path / "frames.jsonl"
    log.touch()
    with LatestStateWriter(tmp_path, topic=STATE) as writer:
        sub = ros.Subscriber(STATE, str, lambda msg: writer.receive(msg.data), queue_size=1)
        original = ros_state_reader.live_policy_rows

        def stream(*args, **kwargs):
            rows = original(*args, **kwargs)
            assert next(rows) is None
            ros.subscribers[ROBOTIQ_INPUT](SimpleNamespace(gACT=1, gGTO=1, gSTA=3, gOBJ=3,
                                                          gFLT=0, gPR=116, gPO=116, gCU=0))
            wait(lambda: matching(ros, STATE, lambda state: state.measurement.gripper_width_m == .04))
            snapshot = read_snapshot(tmp_path)
            ctrl = snapshot["controller_state"]
            state = dict(reader_session_id=snapshot["session_id"], controller_status="disarmed",
                         controller_session_id=ctrl["session_id"], controller_sequence=ctrl["sequence"], status="ok")
            candidate = dict(execution_disabled=True, task=LAB_POLICY_IDS["hammer"], robot_state=state,
                             action=[.1, 0, 0, -.5], sample_ns=time.monotonic_ns())
            log.write_text(json.dumps(dict(execution_disabled=True, scheduler="tracking",
                                           controller_preview=candidate)) + "\n")
            return rows

        monkeypatch.setattr(ros_state_reader, "live_policy_rows", stream)
        try:
            wait(lambda: read_snapshot(tmp_path)["controller_state"])
            result = send_action_preview(ros, str, tmp_path, live_log=log)
            assert result["preview_accepted"] and result["execution_disabled"], result
            assert result["candidate_robotiq_rpr"] == 64
            # Synthetic TCP (.25, .125, .43) starts outside the Hammer box.
            # The read-only preview clips X/Z, preserving the requested -2 mm Y.
            assert result["training_target_clipped"]
            assert result["candidate_target_base_m"] == pytest.approx([.30, .123, .34])
            assert result["candidate_ee_target_base_m"] == pytest.approx([.30, .123, .41])
        finally:
            sub.unregister()
    assert not ros.services and not robot.moves and not robot.stops
    assert ROBOTIQ_OUTPUT not in ros.publishers


@pytest.fixture
def opti_endpoint(tmp_path, monkeypatch):
    monkeypatch.setattr(gripper, "_closed_gpo", None)
    path = tmp_path / "robotiq.profile"
    path.write_text("opti-2f85-228\n")
    gripper.load_gripper_profile(path)
    return dict(gACT=1, gSTA=3, gGTO=1, gOBJ=3, gPR=255, gPO=228, gFLT=0, gCU=0)


@pytest.mark.parametrize("target", [253, 254])
@pytest.mark.parametrize("obj, outcome", [(0, None), (1, "opening_contact"), (2, "closing_contact"), (3, None)])
def test_dynamic_opti_width_does_not_confirm_command(opti_endpoint, target, obj, outcome):
    sample = gripper.gripper_feedback(SimpleNamespace(**dict(opti_endpoint, gPR=target, gOBJ=obj)))
    now = sample["host_observed_monotonic_ns"]
    assert gripper.gripper_width(sample, now, dynamic=True) == 0.
    assert gripper.gripper_width(sample, now) is None
    assert not gripper.lab_closed(sample, now)
    assert gripper.grip_outcome(sample, target, now - 1) == (outcome, 228)
    assert gripper.grip_outcome(sample, 255, now - 1)[0] is None
    assert gripper.gripper_width(sample, now + gripper.ROBOTIQ_MAX_AGE_NS + 1, dynamic=True) is None


def test_button_transient_230_is_not_closed(opti_endpoint):
    from panda_deployment.lab_tasks import LAB_POLICY_IDS
    registers = dict(opti_endpoint, gPR=245, gPO=230, gOBJ=0, gCU=27)
    sample = gripper.gripper_feedback(SimpleNamespace(**registers))
    now = sample["host_observed_monotonic_ns"]
    button = LAB_POLICY_IDS["button"]
    assert gripper.gripper_width(sample, now, dynamic=True, policy=button) is None
    assert gripper.gripper_width(sample, now, dynamic=True, policy=LAB_POLICY_IDS["hammer"]) is None
    assert gripper.gripper_width(sample, now, policy=button) is None
    assert not gripper.lab_closed(sample, now)
    assert gripper.grip_outcome(sample, 245, now - 1) == (None, 230)
    assert gripper.gripper_width(sample, now + gripper.ROBOTIQ_MAX_AGE_NS + 1,
                                 dynamic=True, policy=button) is None
    for change in (dict(gPO=231), dict(gGTO=0), dict(gOBJ=1), dict(gOBJ=2),
                   dict(gOBJ=3), dict(gFLT=5), dict(gPR=230), dict(gPR=1)):
        other = gripper.gripper_feedback(SimpleNamespace(**dict(registers, **change)))
        assert gripper.gripper_width(other, time.monotonic_ns(), dynamic=True, policy=button) is None


def test_button_229_only_estimates_width(opti_endpoint):
    sample = gripper.gripper_feedback(SimpleNamespace(**dict(opti_endpoint, gPO=229)))
    now = sample["host_observed_monotonic_ns"]
    assert gripper.gripper_width(sample, now, dynamic=True) == 0.
    assert gripper.gripper_width(sample, now) is None
    assert not gripper.lab_closed(sample, now)
    assert gripper.grip_outcome(sample, 255, now - 1) == (None, 229)
    assert gripper.gripper_width(sample, now + gripper.ROBOTIQ_MAX_AGE_NS + 1, dynamic=True) is None


@pytest.mark.parametrize("change", [dict(gPO=230), dict(gPO=229,gFLT=5), dict(gPO=255), dict(gFLT=5), dict(gACT=0),
                                    dict(gSTA=1), dict(gOBJ=4), dict(gGTO=2)])
def test_dynamic_opti_rejects_bad_feedback(opti_endpoint, change):
    sample = gripper.gripper_feedback(SimpleNamespace(**dict(opti_endpoint, **change)))
    assert gripper.gripper_width(sample, time.monotonic_ns(), dynamic=True) is None


def test_opti_endpoint_manual_move(gripper_bus, opti_endpoint):
    bus = gripper_bus
    bus.after = [opti_endpoint]
    assert send_gripper(bus.ros, SimpleNamespace, SimpleNamespace, 255, 255, 5) == ("completed", 228)
    bus.publisher.publish.assert_called_once()
    assert bus.publisher.publish.call_args.args[0].rPR == 255


def test_opti_endpoint_readback(opti_endpoint, tmp_path):
    from scripts.panda_gripper_init import inspect
    sample = gripper.gripper_feedback(SimpleNamespace(**opti_endpoint))
    now = sample["host_observed_monotonic_ns"]
    assert inspect(sample) == "ready_closed"
    assert gripper.gripper_width(sample, now) == 0.0
    assert gripper.grip_outcome(sample, 255, now - 1) == ("at_target", 228)
    assert gripper.grip_outcome(sample, 255, now + 1)[0] is None
    stale = now + gripper.ROBOTIQ_MAX_AGE_NS + 1
    assert not gripper.lab_closed(sample, stale)
    assert gripper.gripper_width(sample, stale) is None
    path = tmp_path / "missing"
    gripper.load_gripper_profile(path)
    assert inspect(sample) == "closed_endpoint_unconfirmed"
    assert gripper.gripper_width(sample, now) == pytest.approx(0.08 / 226)
    path.write_text("228")
    with pytest.raises(ValueError, match="Unknown Robotiq profile"):
        gripper.load_gripper_profile(path)


@pytest.mark.parametrize("change", [
    dict(gOBJ=2), dict(gOBJ=1), dict(gOBJ=0), dict(gGTO=0), dict(gPR=228),
    dict(gACT=0), dict(gSTA=1), dict(gFLT=5), dict(gPO=227), dict(gPO=229), dict(gPO=255),
])
def test_opti_endpoint_rejects_unconfirmed_close(opti_endpoint, change):
    sample = gripper.gripper_feedback(SimpleNamespace(**dict(opti_endpoint, **change)))
    now = sample["host_observed_monotonic_ns"]
    assert not gripper.lab_closed(sample, now)
    assert gripper.gripper_width(sample, now) != 0.0
    outcome, _ = gripper.grip_outcome(sample, 255, now - 1)
    assert outcome != "at_target"
    if change == dict(gOBJ=2):
        assert outcome == "closing_contact"


@pytest.mark.parametrize("setup", ["robotiq"], indirect=True)
def test_opti_endpoint_state_only_width(opti_endpoint, setup):
    ros, robot, latest = setup
    for changes, width in [({}, 0.0), (dict(gOBJ=2), None), (dict(gPR=0, gPO=3), 0.08)]:
        ros.subscribers[ROBOTIQ_INPUT](SimpleNamespace(**dict(opti_endpoint, **changes)))
        latest = wait(lambda: matching(ros, STATE, lambda state: state.sequence > latest.sequence
                                      and state.valid and state.measurement.gripper_width_m == width))
        assert latest.controller_status == "disarmed"
    assert not robot.moves
