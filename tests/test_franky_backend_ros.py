import ast
import json
import math
import sys
import threading
import time
import uuid
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree
from unittest.mock import Mock

import numpy as np
import pytest
from panda_deployment import controller as motion_controller, gripper

from helpers.limits import equal_positions

from panda_deployment.control_protocol import (
    ACTION_PREVIEW_RESULT_TOPIC, ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_TTL_NS, PUSH_TASK, REACH_TASK, ActionPreview,
    COMMAND_TTL_NS, RobotCommand, RobotState, decode, encode,
)
from panda_deployment.franky_motion import Limits
from panda_deployment import franky_readonly
from panda_deployment.robot_state import LatestStateWriter, read_snapshot
from scripts import panda_hardware_controller as hardware
from scripts import ros_state_reader
from scripts.ros_state_reader import send_action_preview
from scripts.panda_hardware_controller import (
    ROBOTIQ_INPUT, ROBOTIQ_OUTPUT, STATE, check_ros_transport, run_controller,
    send_gripper,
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
    path = tmp_path / "synthetic.json"
    config = {
        "workspace_min_base_m": [0, 0, 0], "workspace_max_base_m": [1, 1, 1], "position_limits": equal_positions(0.02),
        "existing_uniform_torque_threshold_nm": 1, "existing_uniform_force_threshold_n": 1,
    }
    path.write_text(json.dumps(config))
    limits = Limits.load(path)
    robot = FakeRobot()
    sdk = Mock()
    ros = FakeRos()
    errors = []
    preview_adapter = None
    if param == "hammer-preview":
        from panda_deployment.action_adapter import ActionAdapter
        preview_adapter = ActionAdapter.lab_task("hammer", pad_offsets_by_width_m=[[0,0,0,-.08], [.08,0,0,-.06]])
    if param in ("preview", "reach-preview"):
        config_name = ("policy_reach_cube_ros_smoke.yaml" if param == "reach-preview"
                       else "policy_push_cube_ros_smoke.yaml")
        config = Path(hardware.__file__).resolve().parents[1] / "legacy" / "configs" / config_name
        preview_adapter = hardware.load_preview_adapter(config)

    def serve():
        try:
            run_controller(ros, str, sdk, robot, limits,
                           robotiq_message_type=SimpleNamespace if param in ("robotiq", "hammer-preview") else None,
                           preview_adapter=preview_adapter)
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
    assert not {"/panda_hardware/command", ROBOTIQ_OUTPUT}.intersection(ros.publishers + ros.subscriptions)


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


@pytest.mark.parametrize("setup", ["preview"], indirect=True)
def test_invalid_preview_is_reported_without_disrupting_next_request(setup):
    ros, robot, initial = setup
    receive = ros.subscribers[ACTION_PREVIEW_TOPIC]
    for payload in ('{"kind":', encode(initial)):
        previous = len(ros.warnings)
        receive(SimpleNamespace(data=payload))
        wait(lambda: len(ros.warnings) > previous or None)
        assert ros.warnings[-1].startswith("Panda preview:")
    assert not any(topic == ACTION_PREVIEW_RESULT_TOPIC for topic, _ in ros.messages)
    state = matching(ros, STATE, lambda s: s.valid)
    request = ActionPreview(state.session_id, state.sequence, "c"*32, [.1, 0, 0, 0])
    assert publish_action_request(ros, request)["preview_accepted"]
    assert not robot.moves and robot.stops == 0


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
    command = controller.submit.call_args.args[0]
    assert type(command) is RobotCommand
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
    controller._admission_issue = Mock(return_value=None)  # Isolate the native motion status gate.
    assert controller.arm(policy=hardware.LAB_REACH_TASK) == reason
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
    controller._admission_issue = Mock(return_value=None)  # Exercise workspace checks after Home admission.
    assert controller.arm(policy=hardware.LAB_REACH_TASK) is None
    robot.x, robot.commanded_offset = measured_x, command_offset
    controller.read()
    controller.read()
    command = RobotCommand(controller.session_id, 1, controller.measurement.timestamp_ns,
                           COMMAND_TTL_NS, (target_x, 0.125, 0.5), (0, 0, 0, 1))
    result = controller.submit(encode(command), lambda: False, policy_task=hardware.LAB_REACH_TASK)
    assert result.reason == reason
    assert result.accepted == (reason is None)
    if result.accepted:
        assert len(robot.moves) == 1
        sdk.RelativeDynamicsFactor.assert_called_once_with(*limits.dynamics_factors)
        assert sdk.CartesianMotion.call_args.kwargs["return_when_finished"] is False
    else:
        assert not robot.moves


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



@pytest.mark.parametrize("argv", [
    ["serve", "--confirm-fci-and-collision-settings", "--ros-mode", "local"],
    ["serve", "--confirm-fci-and-collision-settings", "--ros-mode", "action-xyz"],
    ["xyz-access", "--authorize-xyz"], ["send", "--arm", "--target-base-m", "0", "0", "0"],
    ["reset", "--interactive"], ["reset", "--authorize", "--config", "reset.json"],
])
def test_retired_commands_refused_before_hardware(monkeypatch, argv):
    connect = Mock()
    monkeypatch.setattr(hardware, "open_robot", connect)
    monkeypatch.setattr(hardware.ipc, "send_command", Mock())
    with pytest.raises(SystemExit) as exc:
        hardware.main(argv)
    assert exc.value.code == 2
    connect.assert_not_called()
    hardware.ipc.send_command.assert_not_called()


@pytest.mark.parametrize("extra", [
    ["--lab-task", "push_cube"], ["--lab-task", "unknown"],
    ["--action-preview-config", "policy.yaml"], ["--limits", "legacy.json"],
    ["--reset-config", "reset.json"], ["--policy-hz", "20"],
])
def test_non_lab_execution_refused_before_connect(monkeypatch, extra):
    connect = Mock()
    monkeypatch.setattr(hardware, "open_robot", connect)
    assert hardware.main(["serve", "--confirm-fci-and-collision-settings", "--ros-mode", "action-task", *extra]) == 1
    connect.assert_not_called()


@pytest.mark.parametrize("feedback", [False, True])
def test_launch_entry_uses_approved_limits_and_opens_one_connection(tmp_path, monkeypatch, feedback):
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
    hardware.check_ros_transport.assert_called_once_with(networked=True)
    run.assert_called_once_with(ros, str, *connect.return_value, load.return_value,
                                robotiq_message_type=message_type, preview_adapter=None, trace_dir=None, auto_ready=False,
                                robotiq_output_type=None, policy_hz=8.0)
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
    assert limits.configuration_path == "builtin://lab/reach"
    assert limits.dynamics.factors == (.05,)*3
    assert limits.max_speed == .08 and limits.measured_ee_speed_warning_m_s == .04
    assert limits.planning_speed_warning is None
    assert limits.workspace_min == (.235, -.238, .089)
    assert limits.workspace_max == (.735, .162, .449)
    assert run.call_args.args[4] is limits
    adapter = run.call_args.kwargs["preview_adapter"]
    assert isinstance(adapter, ActionAdapter) and adapter.policy_task == hardware.LAB_REACH_TASK
    assert adapter.control.xyz_scale_m == .02 and run.call_args.kwargs["policy_hz"] == 8
    assert run.call_args.kwargs["robotiq_output_type"] is object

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


def test_preview_startup_failure_releases_state_publisher():
    ros, robot, state_pub = FakeRos(), FakeRobot(), Mock()
    ros.Publisher = Mock(side_effect=[state_pub, RuntimeError("preview unavailable")])
    with pytest.raises(RuntimeError, match="preview unavailable"):
        run_controller(ros, str, Mock(), robot, Limits.lab_task("reach"), preview_adapter=Mock())
    assert [call.args[0] for call in ros.Publisher.call_args_list] == [STATE, ACTION_PREVIEW_RESULT_TOPIC]
    state_pub.unregister.assert_called_once_with()
    assert not robot.moves and not robot.stops
