"""ROS1 transport for the isolated Panda SAC Mock Controller (Python 3.8)."""

import math
import re
import threading
import time
from collections import deque

from .control_protocol import (
    PERIOD_NS, CommandReceipt, RobotCommand, RobotMeasurement, RobotState, decode, encode,
)
from .panda_controller import MockRobotBackend, PandaController, SafetyLimits

DEFAULT_NAMESPACE = "/panda_sac_mock"
COMMAND_FILE = "scoped-command.json"
RECEIPT_FILE = "scoped-receipt.json"
MOCK_LIMITS = SafetyLimits((-1, 0, 0), (1, 1, 1), 0.02, 0.2, 0.05, 300_000_000, 400_000_000, 600_000_000)
MOCK_XYZ = (0.0, 0.6, 0.2)


def mock_topics(namespace):
    if not isinstance(namespace, str) or not re.fullmatch(r"/panda_sac_mock(?:/[A-Za-z][A-Za-z0-9_]*)*", namespace):
        raise ValueError("use /panda_sac_mock or one of its child namespaces")
    return tuple(namespace + "/" + name for name in ("state", "candidate", "receipt"))


def check_topic(ros, topic):
    if ros.resolve_name(topic) != topic:
        raise ValueError("Mock control topics cannot be remapped")


def mock_measurement(timestamp_ns):
    return RobotMeasurement(timestamp_ns, MOCK_XYZ, (0, 0, 0, 1), (0,) * 7, (0,) * 7, (0,) * 6, 0.04)


def advance_mock(backend, now_ns, elapsed_ns, follow_targets):
    previous = backend.measurement or mock_measurement(now_ns)
    position = previous.ee_position_base_m
    orientation = previous.ee_quaternion_base_xyzw
    velocity = (0, 0, 0)
    if follow_targets and backend.target is not None and elapsed_ns > 0:
        target = backend.target
        error = tuple(dst - src for dst, src in zip(target.target_ee_position_base_m, position))
        distance = math.hypot(*error)
        dt = elapsed_ns / 1e9
        if distance > 0:
            fraction = min(1.0, MOCK_LIMITS.max_speed_m_s * 0.5 * dt / distance)
            delta = tuple(x * fraction for x in error)
            position = tuple(x + dx for x, dx in zip(position, delta))
            velocity = tuple(dx / dt for dx in delta)
        orientation = target.target_ee_quaternion_base_xyzw
    backend.measurement = RobotMeasurement(now_ns, position, orientation, previous.joint_positions_rad,
                                           previous.joint_velocities_rad_s, velocity + (0, 0, 0),
                                           previous.gripper_width_m)


def command_receipt(controller, raw, *, now_ns, monotonic_ns, enable_mock=False):
    try:
        command = decode(raw)
        if not isinstance(command, RobotCommand):
            raise ValueError("expected robot_command")
    except (ValueError, RecursionError, OverflowError):
        return CommandReceipt(controller.session_id, now_ns, None, None, False,
                              controller.status, "invalid_command")
    decision = controller.submit(command, now_ns=now_ns, monotonic_ns=monotonic_ns,
                                 arm_first_mock_command=enable_mock)
    return CommandReceipt(controller.session_id, now_ns, command.session_id, command.sequence,
                          decision.accepted, controller.status, decision.reason, decision.tracking_error_m)


def run_controller(ros, string_type, namespace, enable_mock, *, follow_targets=True):
    if type(enable_mock) is not bool:
        raise ValueError("enable_mock must be boolean")
    state_topic, command_topic, receipt_topic = mock_topics(namespace)
    for topic in (state_topic, command_topic, receipt_topic):
        check_topic(ros, topic)
    state_pub = ros.Publisher(state_topic, string_type, queue_size=1)
    receipt_pub = ros.Publisher(receipt_topic, string_type, queue_size=8)
    pending = deque(maxlen=1)
    shutdown = threading.Event()
    ros.on_shutdown(shutdown.set)
    sub = ros.Subscriber(command_topic, string_type, lambda msg: pending.append(msg.data), queue_size=1)
    controller = PandaController(MockRobotBackend(), MOCK_LIMITS,
                                 publish_state=lambda state: state_pub.publish(encode(state)))
    next_state_ns = 0
    last_sample_ns = time.monotonic_ns()
    try:
        with controller:
            while not shutdown.is_set() and not ros.is_shutdown():
                now, mono = time.time_ns(), time.monotonic_ns()
                advance_mock(controller.backend, now, mono - last_sample_ns, follow_targets)
                last_sample_ns = mono
                if mono >= next_state_ns:
                    controller.tick(now_ns=now, monotonic_ns=mono)
                    next_state_ns = mono + PERIOD_NS
                try:
                    raw = pending.popleft()
                except IndexError:
                    pass
                else:
                    receipt = command_receipt(controller, raw, now_ns=now, monotonic_ns=mono, enable_mock=enable_mock)
                    receipt_pub.publish(encode(receipt))
                shutdown.wait(0.01)
    finally:
        sub.unregister()
        state_pub.unregister()
        receipt_pub.unregister()


def controller_main():
    import rospy
    from std_msgs.msg import String

    rospy.init_node("panda_sac_controller_yikai", disable_rosout=True, disable_rostime=True)
    run_controller(rospy, String, rospy.get_param("~mock_namespace", DEFAULT_NAMESPACE),
                   rospy.get_param("~enable_mock", False))
