import json
import logging
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from panda_deployment.control_protocol import CommandReceipt, MotionResult, RobotCommand, decode, encode
from panda_deployment.franky_backend import FrankyRobotBackend
from panda_deployment.franky_motion import Limits
from panda_deployment import panda_hardware_ros
from panda_deployment.panda_hardware_ros import (
    ARM, COMMAND, RECEIPT, RESULT, STATE, STOP, require_loopback, run_controller, send_target,
)


class FakeRobot:
    def __init__(self):
        self.x = 0.25
        self.ms = 0
        self.target = None
        self.moves = []
        self.stops = 0
        self.contact = False
        self.hold = False
        self.next_state_error = None
        self.state_threads = set()

    @property
    def state(self):
        self.state_threads.add(threading.get_ident())
        if self.next_state_error is not None:
            error, self.next_state_error = self.next_state_error, None
            raise error
        self.ms += 50
        pose = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, self.x, 0.125, 0.5, 1]
        return SimpleNamespace(
            O_T_EE=pose, O_T_EE_c=pose.copy(), O_dP_EE_c=[0] * 6, O_ddP_EE_c=[0] * 6,
            q=[0] * 7, dq=[0] * 7, robot_mode=SimpleNamespace(name="Move" if self.target else "Idle"),
            time=SimpleNamespace(to_msec=lambda: self.ms), current_errors=[],
            joint_contact=[0] * 7, cartesian_contact=[int(self.contact), 0, 0, 0, 0, 0],
            joint_collision=[0] * 7, cartesian_collision=[0] * 6,
        )

    def move(self, motion, *, asynchronous):
        assert asynchronous and self.target is None
        self.target = motion
        self.moves.append(motion)

    def poll_motion(self):
        if self.target is None:
            return True
        if self.hold:
            return False
        if abs(self.target[0] - self.x) <= 0.00015:
            self.x, self.target = self.target[0], None
            return True
        self.x += 0.00015 if self.target[0] > self.x else -0.00015
        return False

    def stop(self):
        self.stops += 1
        self.target = None

    def join_motion(self, *, timeout):
        return self.target is None


class FakeRos:
    def __init__(self):
        self.messages = []
        self.subscribers = {}
        self.services = {}
        self.closed = False
        self.warnings = []
        self.subscriptions = []

    def resolve_name(self, name):
        return name

    def Publisher(self, name, typ, queue_size):
        def publish(data):
            if name in self.subscribers:
                self.subscribers[name](SimpleNamespace(data=data))
            self.messages.append((name, data))
        return SimpleNamespace(
            publish=publish, get_num_connections=lambda: int(name in self.subscribers), unregister=lambda: None,
        )

    def Subscriber(self, name, typ, callback, queue_size):
        self.subscriptions.append(name)
        self.subscribers[name] = callback
        return SimpleNamespace(unregister=lambda: self.subscribers.pop(name))

    def Service(self, name, typ, callback):
        self.services[name] = callback
        return SimpleNamespace(shutdown=lambda: self.services.pop(name))

    def on_shutdown(self, callback):
        self.shutdown = callback

    def is_shutdown(self):
        return self.closed

    def logwarn(self, message):
        self.warnings.append(message)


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
    from panda_deployment import franky_backend

    if hasattr(request, "param"):
        monkeypatch.setattr(panda_hardware_ros, "ARM_WINDOW_NS", request.param)
    path = tmp_path / "synthetic.json"
    path.write_text(json.dumps({
        "workspace_min_base_m": [0, 0, 0], "workspace_max_base_m": [1, 1, 1], "max_step_m": 0.02,
        "existing_uniform_torque_threshold_nm": 1, "existing_uniform_force_threshold_n": 1,
    }))
    limits = Limits.load(path)
    robot = FakeRobot()
    sdk = SimpleNamespace(
        Affine=lambda translation, quaternion: (translation, quaternion),
        ReferenceType=SimpleNamespace(Absolute="absolute"), RelativeDynamicsFactor=lambda *args: args,
        CartesianMotion=lambda affine, ref, **kwargs: affine[0],
    )
    connect = Mock(return_value=(sdk, robot))
    monkeypatch.setattr(franky_backend, "open_robot", connect)
    with pytest.raises(ValueError, match="confirmed"):
        FrankyRobotBackend.connect(limits, "mock-address")
    connect.assert_not_called()
    backend = FrankyRobotBackend.connect(limits, "mock-address", confirmed=True)
    ros = FakeRos()
    errors = []

    def serve():
        try:
            run_controller(ros, str, object, lambda ok, message: SimpleNamespace(success=ok, message=message), backend)
        except Exception as exc:
            errors.append(exc)
    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    try:
        initial = wait(lambda: matching(ros, STATE, lambda state: state.valid))
        assert initial.controller_status == "disarmed"
        assert initial.measurement.robot_mode == "Idle"
        assert initial.measurement.gripper_width_m is None
        assert robot.moves == []
        yield ros, robot, initial, connect
    finally:
        ros.closed = True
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
    ros, robot, initial, connect = setup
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
    connect.assert_called_once()
    assert len(robot.moves) == 2 and robot.stops == 0


@pytest.mark.parametrize("event", ["stop", "contact", "shutdown"])
def test_fake_ros_stop_fault_and_shutdown_cancel_one_motion(setup, event):
    ros, robot, _, _ = setup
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
    require_loopback(env)
    with pytest.raises(ValueError, match="loopback"):
        require_loopback(dict(env, ROS_IP="invalid"))
    with pytest.raises(ValueError, match="loopback"):
        require_loopback(dict(env, ROS_HOSTNAME="localhost"))


def test_hardware_rejects_expired_and_outside_workspace_without_submitting(setup):
    ros, robot, initial, _ = setup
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
    assert not ros.services[ARM](None).success and not robot.moves


def test_hardware_rejects_replayed_session_and_wrong_orientation(setup):
    ros, robot, initial, _ = setup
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
    assert receipt(ros, rotate).reason == "backend_apply_failed"
    assert not robot.moves


def test_combined_send_connects_before_one_arm_and_submits_once(setup):
    ros, robot, _, _ = setup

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
    ros, robot, _, _ = setup
    caplog.set_level(logging.ERROR, logger="rosout.panda_hardware")
    arm(ros)
    robot.next_state_error = OSError("synthetic native read error")
    fault = wait(lambda: matching(
        ros, STATE, lambda state: state.controller_status == "fault" and state.valid,
    ))
    assert fault.fault_reason == "backend_state_failed"
    assert fault.measurement.robot_mode == "Idle"
    assert "Franky read_measurement failed in controller status armed" in caplog.text
    assert "OSError: synthetic native read error" in caplog.text
    assert "Traceback" in caplog.text
    request = Mock()
    with pytest.raises(RuntimeError, match="fault: backend_state_failed"):
        send_target(ros, str, (0.251, 0.125, 0.5), request_arm=request)
    request.assert_not_called()
    assert not ros.services[ARM](None).success and not robot.moves


@pytest.mark.parametrize("setup", [200_000_000], indirect=True)
def test_arm_window_expires_without_automatic_rearm(setup, monkeypatch):
    ros, robot, _, _ = setup
    armed = arm(ros)
    wait(lambda: matching(ros, STATE, lambda state: state.sequence > armed.sequence
                          and state.controller_status == "disarmed"))
    monkeypatch.setattr(panda_hardware_ros, "SEND_WAIT_S", 0.15)
    with pytest.raises(RuntimeError, match="last status=disarmed"):
        send_target(ros, str, (0.251, 0.125, 0.5))
    assert not robot.moves


def test_combined_send_rejects_bad_target_before_arm(setup):
    ros, robot, _, _ = setup
    request = Mock()
    with pytest.raises(ValueError, match="finite number"):
        send_target(ros, str, (float("nan"), 0.125, 0.5), request_arm=request)
    request.assert_not_called()
    assert not robot.moves


def test_combined_send_reports_missing_state_without_arming(monkeypatch):
    ros = FakeRos()
    receive = Mock()
    ros.Subscriber(COMMAND, str, receive, queue_size=1)
    monkeypatch.setattr(panda_hardware_ros, "SEND_WAIT_S", 0.05)
    request = Mock()
    with pytest.raises(RuntimeError, match="no messages received on /panda_hardware/state"):
        send_target(ros, str, (0.251, 0.125, 0.5), request_arm=request)
    request.assert_not_called()
    receive.assert_not_called()
    assert STATE not in ros.subscribers
