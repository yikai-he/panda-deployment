"""Local ROS1 endpoint for supervised Franky one-shot commands."""

import os
import threading
import time
from collections import deque
from urllib.parse import urlparse

from .control_protocol import RobotCommand, RobotState, decode, encode
from .franky_motion import POLL_S
from .panda_controller import PandaController, SafetyLimits
from .sac_mock_ros import command_receipt

NAMESPACE = "/panda_hardware"
STATE = NAMESPACE + "/state"
COMMAND = NAMESPACE + "/command"
RECEIPT = NAMESPACE + "/receipt"
RESULT = NAMESPACE + "/result"
ARM = NAMESPACE + "/arm"
STOP = NAMESPACE + "/stop"
ARM_WINDOW_NS = 10_000_000_000
COMMAND_TTL_NS = 1_000_000_000


def require_loopback(environ=None):
    environ = os.environ if environ is None else environ
    master = urlparse(environ.get("ROS_MASTER_URI", ""))
    if (master.scheme != "http" or master.hostname != "127.0.0.1" or not master.port
            or environ.get("ROS_IP") != "127.0.0.1" or environ.get("ROS_HOSTNAME")
            or environ.get("ROS_IPV6") == "on"):
        raise ValueError("use an isolated IPv4 loopback ROS master and ROS_IP=127.0.0.1 with ROS_HOSTNAME unset")


def check_names(ros):
    if any(ros.resolve_name(name) != name for name in (STATE, COMMAND, RECEIPT, RESULT, ARM, STOP)):
        raise ValueError("hardware topics and services cannot be remapped")


def run_controller(ros, string_type, trigger_type, trigger_response, backend):
    active_limits = backend.limits
    safety = SafetyLimits(
        active_limits.workspace_min, active_limits.workspace_max, active_limits.max_step,
        active_limits.max_speed, active_limits.max_step, active_limits.state_age_ns,
        COMMAND_TTL_NS, ARM_WINDOW_NS,
    )
    pending = deque(maxlen=1)
    arm, stop, shutdown = threading.Event(), threading.Event(), threading.Event()
    resources = []
    controller = PandaController(backend, safety)
    with controller:
        try:
            check_names(ros)
            pubs = [ros.Publisher(name, string_type, queue_size=8) for name in (STATE, RECEIPT, RESULT)]
            resources.extend(pub.unregister for pub in pubs)
            state_pub, receipt_pub, result_pub = pubs
            controller.publish_state = lambda state: state_pub.publish(encode(state))
            controller.publish_result = lambda result: result_pub.publish(encode(result))

            def request_arm(_):
                if controller.status != "disarmed" or stop.is_set() or shutdown.is_set():
                    return trigger_response(False, "controller is not available for arming")
                arm.set()
                return trigger_response(True, "arm requested; wait for armed state")

            def request_stop(_):
                stop.set()
                return trigger_response(True, "stop requested; check state and motion result")

            ros.on_shutdown(shutdown.set)
            sub = ros.Subscriber(COMMAND, string_type, lambda msg: pending.append(msg.data), queue_size=1)
            resources.append(sub.unregister)
            for name, handler in ((ARM, request_arm), (STOP, request_stop)):
                service = ros.Service(name, trigger_type, handler)
                resources.append(service.shutdown)
            try:
                while not shutdown.is_set() and not ros.is_shutdown():
                    now, mono = time.time_ns(), time.monotonic_ns()
                    try:
                        raw = pending.popleft()
                    except IndexError:
                        raw = None
                    if stop.is_set():
                        stop.clear()
                        arm.clear()
                        controller.stop()
                    if arm.is_set():
                        arm.clear()
                        decision = controller.arm_hardware(now_ns=now, monotonic_ns=mono)
                        if not decision.accepted:
                            ros.logwarn(f"Panda arm refused: {decision.reason}")
                    elif raw is None or controller.status != "armed":
                        controller.tick(now_ns=now, monotonic_ns=mono)
                    if raw is not None and not stop.is_set() and not shutdown.is_set():
                        receipt_pub.publish(encode(command_receipt(
                            controller, raw, now_ns=now, monotonic_ns=mono,
                        )))
                    shutdown.wait(POLL_S)
            finally:
                # The result publisher must still be live when a shutdown stops a move.
                controller.close()
        finally:
            for close in reversed(resources):
                close()


def send_target(ros, string_type, target):
    """Publish one absolute position with the controller's current held orientation."""
    check_names(ros)
    pub = ros.Publisher(COMMAND, string_type, queue_size=1)
    # A connection and a fresh armed state must exist before stamping the command.
    deadline = time.monotonic() + 3
    try:
        while time.monotonic() < deadline:
            if pub.get_num_connections() != 1:
                time.sleep(POLL_S)
                continue
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            state = decode(ros.wait_for_message(STATE, string_type, timeout=remaining).data)
            if not isinstance(state, RobotState):
                raise ValueError("unexpected state message")
            now = time.time_ns()
            if state.controller_status == "armed" and state.valid and 0 <= now - state.timestamp_ns <= COMMAND_TTL_NS:
                orientation = state.measurement.commanded_ee_quaternion_base_xyzw
                if orientation is None or state.measurement.robot_mode != "Idle":
                    raise ValueError("controller state lacks a stationary commanded orientation")
                if pub.get_num_connections() != 1:
                    continue
                command = RobotCommand(state.session_id, now, now, COMMAND_TTL_NS, target, orientation)
                # Retain the publisher while rospy sends its asynchronous queue.
                pub.publish(encode(command))
                time.sleep(0.1)
                return command
        raise RuntimeError("no fresh armed Panda state or unique command subscriber")
    finally:
        pub.unregister()
