"""Local ROS1 endpoint for supervised Franky one-shot commands."""

import logging
import os
import threading
import time
from collections import deque
from urllib.parse import urlparse

from .control_protocol import RobotCommand, RobotState, decode, encode, finite_vector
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
SEND_WAIT_S = 3.0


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
    controller = PandaController(backend, safety, logger=logging.getLogger("rosout.panda_hardware"))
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
                    if stop.is_set():
                        stop.clear()
                        arm.clear()
                        controller.stop()
                    if arm.is_set():
                        arm.clear()
                        decision = controller.arm_hardware(now_ns=now, monotonic_ns=mono)
                        if not decision.accepted:
                            ros.logwarn(f"Panda arm refused: {decision.reason}")
                    else:
                        # Arming already samples the backend. Defer any pending command one cycle.
                        try:
                            raw = pending.popleft()
                        except IndexError:
                            raw = None
                        if raw is None or controller.status != "armed":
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


def send_target(ros, string_type, target, *, request_arm=None):
    """Use one state subscription and optionally request exactly one arm."""
    check_names(ros)
    target = finite_vector(target, 3, "target_base_m")
    pending = deque(maxlen=1)
    pub = ros.Publisher(COMMAND, string_type, queue_size=1)
    sub = None
    state = None
    arm_state = None
    try:
        sub = ros.Subscriber(STATE, string_type, lambda msg: pending.append(msg.data), queue_size=1)
        deadline = time.monotonic() + SEND_WAIT_S
        while time.monotonic() < deadline and not ros.is_shutdown():
            try:
                raw = pending.popleft()
            except IndexError:
                pass
            else:
                state = decode(raw)
                if not isinstance(state, RobotState):
                    raise ValueError("unexpected state message")
                if state.controller_status in ("fault", "stopped", "closed"):
                    reason = f": {state.fault_reason}" if state.fault_reason else ""
                    raise RuntimeError(f"Panda controller is {state.controller_status}{reason}")
                if arm_state is not None and state.session_id != arm_state.session_id:
                    raise RuntimeError("Panda controller session changed after arm request")
            now = time.time_ns()
            if (state is None or not state.valid or not 0 <= now - state.timestamp_ns <= COMMAND_TTL_NS
                    or pub.get_num_connections() != 1):
                time.sleep(POLL_S)
                continue
            if request_arm is not None:
                if state.controller_status != "disarmed":
                    raise RuntimeError(f"arm request requires disarmed state, got {state.controller_status}")
                response = request_arm()
                if not response.success:
                    raise RuntimeError(f"Panda arm refused: {response.message}")
                arm_state, request_arm = state, None
                deadline = time.monotonic() + SEND_WAIT_S
            elif (state.controller_status == "armed"
                  and (arm_state is None or state.sequence > arm_state.sequence)):
                orientation = state.measurement.commanded_ee_quaternion_base_xyzw
                if orientation is None or state.measurement.robot_mode != "Idle":
                    raise ValueError("controller state lacks a stationary commanded orientation")
                command = RobotCommand(state.session_id, now, now, COMMAND_TTL_NS, target, orientation)
                # Retain the publisher while rospy sends its asynchronous queue.
                pub.publish(encode(command))
                time.sleep(0.1)
                return command
            time.sleep(POLL_S)
        if ros.is_shutdown():
            raise RuntimeError("ROS shut down before command submission")
        if state is None:
            raise RuntimeError(f"no messages received on {STATE}")
        if pub.get_num_connections() != 1:
            raise RuntimeError(f"expected one command subscriber, got {pub.get_num_connections()}")
        raise RuntimeError(f"no fresh armed Panda state (last status={state.controller_status}, valid={state.valid})")
    finally:
        if sub is not None:
            sub.unregister()
        pub.unregister()
