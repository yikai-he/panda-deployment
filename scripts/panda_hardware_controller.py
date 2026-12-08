#!/usr/bin/env python3
"""Franky ROS1 endpoint for local one-shot motion, telemetry and action previews."""

import argparse
import ipaddress
import json
import logging
import math
import os
import socket
import sys
import threading
import time
import uuid
from collections import deque
from copy import deepcopy
from dataclasses import asdict
from pathlib import Path
from urllib.parse import urlparse

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.control_protocol import (
    ACTION_PREVIEW_RESULT_TOPIC, ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_TTL_NS, HARDWARE_RESULT_TOPIC, HARDWARE_STATE_TOPIC,
    ActionPreview, CommandReceipt, MotionResult, RobotCommand, RobotMeasurement, RobotState, decode, encode, finite_vector,
)
from panda_deployment.franky_motion import (
    Limits, MIN_OBSERVED_M, ORIENTATION_TOLERANCE_RAD, POLL_S, check_motion_safety, check_robot_interlocks,
    check_sample_timing, check_translation, commanded_pose, landing_tolerance_m, make_motion, open_robot,
    orientation_error, planner_start, stationary_issue, stop_motion,
)
from panda_deployment.franky_readonly import FrankyReadOnlyBackend, read_robotiq_registers
from panda_deployment.robot_state import private_directory


NAMESPACE = "/panda_hardware"
STATE = HARDWARE_STATE_TOPIC
COMMAND = NAMESPACE + "/command"
RECEIPT = NAMESPACE + "/receipt"
RESULT = HARDWARE_RESULT_TOPIC
ARM = NAMESPACE + "/arm"
STOP = NAMESPACE + "/stop"
ROBOTIQ_INPUT = "/Robotiq2FGripperRobotInput"
ROBOTIQ_OUTPUT = "/Robotiq2FGripperRobotOutput"
ROBOTIQ_MAX_AGE_NS = 300_000_000
ROBOTIQ_MAX_WIDTH_M = 0.08
ROBOTIQ_MOVE_TIMEOUT_S = 5.0
ROBOTIQ_POSITION_TOLERANCE = 3  # Encoder counts, including the observed open endpoint offset.
ARM_WINDOW_NS = 10_000_000_000
COMMAND_TTL_NS = 1_000_000_000
SEND_WAIT_S = 3.0
XYZ_SOCKET = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}") / "panda-action-xyz.sock"
XYZ_HEARTBEAT_TIMEOUT_NS = 500_000_000


def check_ros_transport(environ=None, *, networked=False):
    environ = os.environ if environ is None else environ
    master = urlparse(environ.get("ROS_MASTER_URI", ""))
    ros_ip = environ.get("ROS_IP", "")
    ipv4 = not environ.get("ROS_HOSTNAME") and environ.get("ROS_IPV6") != "on"
    if networked:
        if not (ipv4 and master.scheme == "http" and master.port and not master.username
                and master.path in ("", "/") and not master.query and not master.fragment):
            raise ValueError("networked ROS mode needs an HTTP IPv4 ROS Master and ROS_HOSTNAME unset")
        for value in (master.hostname, ros_ip):
            address = ipaddress.IPv4Address(value)
            if address.is_unspecified or address.is_multicast or address.is_reserved:
                raise ValueError("ROS Master and ROS_IP must be unicast IPv4 addresses")
    elif not (ipv4 and master.scheme == "http" and master.hostname == ros_ip == "127.0.0.1" and master.port):
        raise ValueError("use an isolated IPv4 loopback ROS master and ROS_IP=127.0.0.1 with ROS_HOSTNAME unset")


def check_names(ros):
    if any(ros.resolve_name(name) != name for name in (
            STATE, COMMAND, RECEIPT, RESULT, ARM, STOP, ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_RESULT_TOPIC)):
        raise ValueError("hardware topics and services cannot be remapped")


def robotiq_ready(registers):
    return registers["gACT"] == 1 and registers["gSTA"] == 3 and registers["gFLT"] == 0


def load_preview_adapter(path):
    import numpy as np
    import yaml

    from panda_deployment.action_adapter import ActionAdapter

    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    state = config["robot_state"]
    if (state["source"] != "ros1" or state["frame"] != "robot_base" or state["tcp_reference"] != "ee_proxy"
            or state.get("topic", STATE) != STATE):
        raise ValueError("action preview requires the hardware ROS policy YAML with the existing EE-to-TCP offset")
    ee_from_tcp = np.eye(4)
    ee_from_tcp[:3, 3] = finite_vector(state.get("tcp_offset_ee_m"), 3, "robot_state.tcp_offset_ee_m")
    return ActionAdapter(config["calibration"]["T_policy_world_base"], ee_from_tcp=ee_from_tcp)


def poll_xyz_access(channel, arm, stop):
    for _ in range(16):
        try:
            data = channel.recv(128)
        except BlockingIOError:
            return
        if data == b"stop":
            stop.set()
            return
        if arm is not None and data.isdigit() and 0 <= time.monotonic_ns() - int(data) < COMMAND_TTL_NS:
            arm.set()


class Controller:
    """The ROS loop owns the SDK and all motion transitions."""

    def __init__(self, sdk, robot, limits, publish_result):
        self.sdk = sdk
        self.robot = robot
        self.limits = limits
        self.publish_result = publish_result
        self.log = logging.getLogger("rosout.panda_hardware")
        self.raw = self.sample = self.measurement = None
        self.reader = FrankyReadOnlyBackend(self._read_native)
        self.gripper_lock = threading.Lock()
        self.gripper_sample = None
        self.read_failed = False
        self.session_id = uuid.uuid4().hex
        self.sequence = self.last_command_sequence = self.last_command_timestamp = 0
        self.status = "disarmed"
        self.fault_reason = None
        self.armed_at_ns = self.arm_until_ns = self.arm_position = None
        self.command = self.start = self.deadline_ns = None
        self.joined = False

    def _read_native(self):
        self.raw = self.robot.state
        return self.raw

    def receive_gripper(self, message):
        with self.gripper_lock:
            self.gripper_sample = None
            try:
                sample = read_robotiq_registers(message)
            except ValueError:
                return
            registers = sample["registers"]
            if robotiq_ready(registers):
                width = (229 - registers["gPO"]) / 226 * ROBOTIQ_MAX_WIDTH_M
                self.gripper_sample = (sample["host_observed_monotonic_ns"], min(ROBOTIQ_MAX_WIDTH_M, max(0.0, width)))

    def _gripper_width(self):
        with self.gripper_lock:
            sample = self.gripper_sample
        if sample is not None and 0 <= time.monotonic_ns() - sample[0] <= ROBOTIQ_MAX_AGE_NS:
            return sample[1]
        return None

    def read(self):
        previous = self.sample
        self.sample = self.measurement = None
        reason = "backend_state_failed"
        try:
            sample = self.reader.read_state()
            reason = "invalid_or_stale_robot_state"
            check_sample_timing(sample, previous, self.limits)
            reason = "backend_state_failed"
            _, orientation = commanded_pose(self.raw)
            velocity = sample.estimated_cartesian_velocity_base if previous is not None else None
            self.measurement = RobotMeasurement(
                sample.host_observed_unix_ns, sample.ee_position_base_m, sample.ee_quaternion_base_xyzw,
                sample.joint_positions_rad, sample.joint_velocities_rad_s,
                None if velocity is None else velocity.linear_m_s + velocity.angular_rad_s, self._gripper_width(),
                robot_mode=sample.robot_mode, commanded_ee_quaternion_base_xyzw=orientation,
            )
            self.sample = sample
        except Exception:
            status = self.status
            report = not self.read_failed or status in ("armed", "moving")
            self.read_failed = True
            try:
                if status in ("armed", "moving"):
                    self.stop(reason)
            finally:
                if report:
                    self.log.exception("Franky state read failed in controller status %s (%s)", status, reason)
        else:
            self.read_failed = False

    def state(self):
        self.sequence += 1
        stamp = self.measurement.timestamp_ns if self.measurement is not None else time.time_ns()
        return RobotState(self.session_id, self.sequence, stamp, self.status, self.measurement is not None,
                          self.measurement, self.fault_reason)

    def _admission_issue(self):
        if self.measurement is None or self.measurement.cartesian_velocity_base is None:
            return "fresh_state_and_velocity_required"
        try:
            check_sample_timing(self.sample, None, self.limits)
            check_motion_safety(self.sample, self.raw, self.limits)
        except (ValueError, RuntimeError) as exc:
            return str(exc)
        return stationary_issue(self.sample.joint_velocities_rad_s)

    def arm(self):
        if self.status != "disarmed":
            return f"controller_{self.status}"
        issue = self._admission_issue()
        if issue is not None:
            return issue
        self.armed_at_ns = time.time_ns()
        self.arm_until_ns = time.monotonic_ns() + ARM_WINDOW_NS
        self.arm_position = self.sample.ee_position_base_m
        self.status = "armed"
        return None

    def _rejected(self, command, reason, error=None):
        return CommandReceipt(self.session_id, time.time_ns(),
                              None if command is None else command.session_id,
                              None if command is None else command.sequence,
                              False, self.status, reason, error)

    def submit(self, wire, interrupted, *, expires_ns=None):
        try:
            command = decode(wire)
            if not isinstance(command, RobotCommand):
                raise ValueError("expected robot_command")
        except (ValueError, RecursionError, OverflowError):
            return self._rejected(None, "invalid_command")
        if self.status != "armed":
            return self._rejected(command, self.fault_reason or f"controller_{self.status}")
        if command.session_id != self.session_id:
            return self._rejected(command, "session_mismatch")
        if command.sequence <= self.last_command_sequence:
            return self._rejected(command, "duplicate_or_out_of_order_command")
        self.last_command_sequence = command.sequence
        if command.valid_for_ns > COMMAND_TTL_NS:
            return self._rejected(command, "command_validity_limit")
        if not 0 <= time.time_ns() - command.timestamp_ns < command.valid_for_ns:
            return self._rejected(command, "expired_or_future_command")
        if command.timestamp_ns < self.armed_at_ns:
            return self._rejected(command, "command_predates_arm")
        if command.timestamp_ns <= self.last_command_timestamp:
            return self._rejected(command, "out_of_order_command_timestamp")
        self.last_command_timestamp = command.timestamp_ns
        if command.target_gripper_width_m is not None:
            return self._rejected(command, "gripper_mapping_unverified")

        # A safety refusal consumes this one-shot authorization.
        self.status = "disarmed"
        issue = self._admission_issue()
        if issue is not None:
            self.log.warning("Panda command refused: %s", issue)
            return self._rejected(command, issue)
        actual = self.sample.ee_position_base_m
        target = command.target_ee_position_base_m
        error = math.dist(actual, target)
        if not self.limits.contains(target):
            return self._rejected(command, "target_outside_workspace", error if math.isfinite(error) else None)
        if max(error, math.dist(self.arm_position, target)) > self.limits.max_step:
            return self._rejected(command, "target_step_limit", error if math.isfinite(error) else None)
        try:
            commanded, orientation = planner_start(self.raw, self.sample)
            if orientation_error(command.target_ee_quaternion_base_xyzw, orientation) > 1e-4:
                raise ValueError("target must hold the current commanded EE orientation")
            check_translation(actual, commanded, target, self.limits)
            if error < MIN_OBSERVED_M:
                raise ValueError("target is too close to the measured EE for a one-shot motion")
        except (ValueError, RuntimeError) as exc:
            self.log.warning("Panda command refused: %s", exc)
            return self._rejected(command, str(exc), error)
        try:
            motion = make_motion(self.sdk, target, orientation, self.limits)
            if interrupted():
                return self._rejected(command, "stop_requested", error)
            now = time.monotonic_ns()
            if now >= self.arm_until_ns:
                return self._rejected(command, "arm_window_expired", error)
            if ((expires_ns is not None and now >= expires_ns)
                    or not 0 <= time.time_ns() - command.timestamp_ns < command.valid_for_ns):
                return self._rejected(command, "expired_or_future_command", error)
            if now - self.sample.host_observed_monotonic_ns > self.limits.state_age_ns:
                return self._rejected(command, "invalid_or_stale_robot_state", error)
            self.start, self.command, self.joined = self.sample, command, False
            self.deadline_ns = now + int(self.limits.timeout * 1e9)
            self.robot.move(motion, asynchronous=True)
        except Exception:
            try:
                self.stop("backend_apply_failed")
            finally:
                self.log.exception("Franky motion submission failed")
            return self._rejected(command, self.fault_reason, error)
        self.status = "moving"
        return CommandReceipt(self.session_id, time.time_ns(), command.session_id, command.sequence,
                              True, self.status, tracking_error_m=error)

    def supervise(self):
        if self.status not in ("armed", "moving"):
            return
        now = time.monotonic_ns()
        if self.status == "armed" and now >= self.arm_until_ns:
            self.status = "disarmed"
            return
        if self.status == "moving" and now >= self.deadline_ns:
            self.stop("motion_completion_timeout")
            return
        try:
            actual = self.sample.ee_position_base_m
            if self.status == "armed":
                check_robot_interlocks(self.sample, self.raw, self.limits, active=True)
                if math.dist(actual, self.arm_position) > self.limits.max_step:
                    self.stop("tracking_error_limit")
                return

            check_motion_safety(self.sample, self.raw, self.limits, active=True)
            start = self.start.ee_position_base_m
            target = self.command.target_ee_position_base_m
            error = math.dist(actual, target)
            if (max(error, math.dist(actual, start)) > self.limits.max_step
                    or orientation_error(self.sample.ee_quaternion_base_xyzw, self.start.ee_quaternion_base_xyzw)
                    > ORIENTATION_TOLERANCE_RAD):
                raise ValueError("measured EE exceeded the motion bounds")

            if not self.joined:
                self.joined = self.robot.poll_motion()
                return  # Confirm the endpoint using a state sample read after the SDK finished.
            if self.sample.robot_mode != "Idle" or stationary_issue(self.sample.joint_velocities_rad_s) is not None:
                return  # The existing motion deadline also bounds settling.
        except Exception:
            try:
                self.stop("motion_supervision_failed")
            finally:
                self.log.exception("Franky motion supervision failed")
            return
        distance = math.dist(start, target)
        progress = sum((p - a) * (t - a) / distance for p, a, t in zip(actual, start, target))
        if error <= landing_tolerance_m(distance) and progress >= distance / 4:
            self.status = "disarmed"
            self._finish("completed", error=error)
        else:
            self.stop("target_not_reached", error=error)

    def _finish(self, status, reason=None, error=None):
        command, self.command = self.command, None
        if command is not None:
            self.publish_result(MotionResult(self.session_id, command.sequence, time.time_ns(), status, reason, error))

    def stop(self, fault=None, *, error=None):
        accepted = self.status == "moving"
        if self.fault_reason is None:
            self.fault_reason = fault
        if self.command is not None and not self.joined:
            if not stop_motion(self.robot, lambda event, **fields: self.log.warning("%s: %s", event, fields)):
                self.fault_reason = self.fault_reason or "controlled_stop_failed"
        self.status = "fault" if self.fault_reason else "stopped"
        if not accepted:
            self.command = None
        elif self.fault_reason:
            self._finish("failed", self.fault_reason, error)
        else:
            self._finish("stopped", "stop_requested")


def preview_action(controller, adapter, request, measurements, last_sequence):
    result = {"request_id": request.request_id, "session_id": request.session_id,
              "state_sequence": request.state_sequence, "controller_session_id": controller.session_id,
              "raw_action": request.action, "preview_accepted": False, "execution_disabled": True,
              "tcp_validation_status": "unverified", "rejection_reason": None}
    if request.session_id != controller.session_id:
        result["rejection_reason"] = "controller_session_mismatch"
    elif request.state_sequence <= last_sequence:
        result["rejection_reason"] = "duplicate_or_old_preview"
    elif controller.measurement is None or controller.measurement.robot_mode != "Idle":
        result["rejection_reason"] = "valid_idle_state_required"
    else:
        result["rejection_reason"] = "expired_or_unknown_preview_state"
        for sequence, stamp, measurement in reversed(measurements):
            if sequence != request.state_sequence:
                continue
            if 0 <= time.monotonic_ns() - stamp <= ACTION_PREVIEW_TTL_NS:
                last_sequence = sequence
                try:
                    candidate = adapter.preview(request.action, measurement=measurement)
                    result.update(asdict(candidate))
                    if candidate.candidate_ee_target_base_m is None:
                        raise ValueError("EE-to-TCP offset is required for action preview")
                    commanded, _ = commanded_pose(controller.raw)
                    check_translation(controller.measurement.ee_position_base_m, commanded,
                                      candidate.candidate_ee_target_base_m, controller.limits, allow_zero=True)
                except ValueError as exc:
                    result["rejection_reason"] = str(exc)
                else:
                    adapter.accept(candidate)
                    result.update(preview_accepted=True, rejection_reason=None)
            break
    return result, last_sequence


def submit_xyz_action(controller, adapter, request, measurements, arm_sequence, interrupted):
    reply = {"request_id": request.request_id, "session_id": request.session_id, "state_sequence": request.state_sequence,
             "xyz_receipt": True, "accepted": False, "gripper_execution_disabled": True,
             "tcp_validation_status": "unverified", "rejection_reason": None}
    if request.session_id != controller.session_id:
        reply["rejection_reason"] = "controller_session_mismatch"
    elif controller.status != "armed" or time.monotonic_ns() >= controller.arm_until_ns:
        reply["rejection_reason"] = "local_xyz_authorization_required"
    elif request.state_sequence <= arm_sequence:
        reply["rejection_reason"] = "xyz_action_must_follow_local_authorization"
    else:
        anchor = next(((stamp, measurement) for sequence, stamp, measurement in reversed(measurements)
                       if sequence == request.state_sequence), None)
        now = time.monotonic_ns()
        if anchor is None or not 0 <= now - anchor[0] < ACTION_PREVIEW_TTL_NS:
            reply["rejection_reason"] = "expired_or_unknown_xyz_state"
            return reply, None
        try:
            if not any(request.action[:3]):
                raise ValueError("a nonzero XYZ policy action is required")
            if controller.measurement is None:
                raise ValueError("fresh_state_and_velocity_required")
            candidate = adapter.preview(request.action, measurement=controller.measurement,
                                        commanded_orientation=controller.measurement.commanded_ee_quaternion_base_xyzw,
                                        require_seed_in_bounds=True)
            command = RobotCommand(controller.session_id, request.state_sequence, anchor[1].timestamp_ns, COMMAND_TTL_NS,
                                   candidate.candidate_ee_target_base_m, candidate.candidate_ee_quaternion_base_xyzw)
        except ValueError as exc:
            reply["rejection_reason"] = str(exc)
        else:
            receipt = controller.submit(encode(command), interrupted, expires_ns=anchor[0] + ACTION_PREVIEW_TTL_NS)
            reply.update(accepted=receipt.accepted, rejection_reason=receipt.reason, command_sequence=command.sequence,
                         target_ee_position_base_m=command.target_ee_position_base_m,
                         target_tcp_world_m=candidate.accumulated_target_world_m)
            if receipt.accepted:
                return reply, candidate
        if controller.status == "armed":
            controller.status = "disarmed"  # An eligible submission consumes the local authorization even on refusal.
    return reply, None


def run_controller(ros, string_type, trigger_type, trigger_response, sdk, robot, limits, *,
                   state_only=True, robotiq_message_type=None, preview_adapter=None, execute_xyz=False):
    check_names(ros)
    if preview_adapter is not None and not state_only:
        raise ValueError("action preview requires state-only mode")
    if execute_xyz and (not state_only or preview_adapter is None):
        raise ValueError("XYZ execution requires the network preview interface")
    pending = deque(maxlen=1)
    arm, stop, shutdown = threading.Event(), threading.Event(), threading.Event()
    resources = []
    controller = None
    xyz_channel = xyz_candidate = xyz_request = None
    arm_sequence = last_xyz_message_ns = 0

    def interrupted():
        return stop.is_set() or shutdown.is_set() or ros.is_shutdown()

    def xyz_interrupted():
        poll_xyz_access(xyz_channel, None, stop)
        return interrupted() or preview_sub.get_num_connections() != 1

    try:
        if execute_xyz:
            xyz_adapter = deepcopy(preview_adapter)
            xyz_adapter.reset()
            private_directory(XYZ_SOCKET.parent)
            xyz_channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
            resources.append(xyz_channel.close)
            xyz_channel.bind(str(XYZ_SOCKET))
            resources.append(lambda: XYZ_SOCKET.unlink(missing_ok=True))
            xyz_channel.setblocking(False)
        publishers = []
        topics = (STATE, RECEIPT, RESULT) if not state_only else (STATE,)
        if execute_xyz:
            topics += (RESULT,)
        for name in topics:
            publisher = ros.Publisher(name, string_type, queue_size=1 if name == STATE else 8)
            publishers.append(publisher)
            resources.append(publisher.unregister)
        state_pub = publishers[0]

        def publish_result(result):
            nonlocal xyz_candidate
            if xyz_candidate is not None:
                if result.status == "completed":
                    xyz_adapter.accept(xyz_candidate)
                xyz_candidate = None
            publishers[-1].publish(encode(result))

        controller = Controller(sdk, robot, limits, publish_result)

        def request_arm(_):
            if controller.status != "disarmed" or interrupted():
                return trigger_response(False, "controller is not available for arming")
            arm.set()
            return trigger_response(True, "arm requested; wait for armed state")

        def request_stop(_):
            stop.set()
            return trigger_response(True, "stop requested; check state and motion result")

        ros.on_shutdown(shutdown.set)
        if state_only and robotiq_message_type is not None:
            resources.append(ros.Subscriber(
                ROBOTIQ_INPUT, robotiq_message_type, controller.receive_gripper, queue_size=1,
            ).unregister)
        if preview_adapter is not None:
            recent = deque(maxlen=64)
            last_preview_sequence = 0
            preview_pub = ros.Publisher(ACTION_PREVIEW_RESULT_TOPIC, string_type, queue_size=1)
            resources.append(preview_pub.unregister)
            preview_sub = ros.Subscriber(
                ACTION_PREVIEW_TOPIC, string_type, lambda msg: pending.append(msg.data), queue_size=1,
            )
            resources.append(preview_sub.unregister)
        if not state_only:
            resources.append(ros.Subscriber(
                COMMAND, string_type, lambda msg: pending.append(msg.data), queue_size=1,
            ).unregister)
            for name, handler in ((ARM, request_arm), (STOP, request_stop)):
                resources.append(ros.Service(name, trigger_type, handler).shutdown)
        while not shutdown.is_set() and not ros.is_shutdown():
            if xyz_channel is not None:
                poll_xyz_access(xyz_channel, arm if controller.status == "disarmed" else None, stop)
            if stop.is_set():
                controller.stop()
                arm.clear()
                stop.clear()
            controller.read()
            if execute_xyz and controller.status == "moving" and (
                    preview_sub.get_num_connections() != 1
                    or time.monotonic_ns() - last_xyz_message_ns >= XYZ_HEARTBEAT_TIMEOUT_NS):
                controller.stop("xyz_action_sender_disconnected")
            if (not state_only or execute_xyz) and not interrupted():
                controller.supervise()
                if arm.is_set():
                    arm.clear()
                    issue = controller.arm()
                    if issue is not None:
                        ros.logwarn(f"Panda arm refused: {issue}")
                    elif execute_xyz:
                        arm_sequence = controller.sequence
                        # The sample read on this tick predates the grant. Publish armed with the next sample.
                        shutdown.wait(POLL_S)
                        continue
                elif not state_only and pending:
                    publishers[1].publish(encode(controller.submit(pending.popleft(), interrupted)))
            state = controller.state()
            if preview_adapter is not None:
                if state.valid and state.measurement.robot_mode == "Idle":
                    recent.append((state.sequence, controller.sample.host_observed_monotonic_ns, state.measurement))
                else:
                    recent.clear()
                    preview_adapter.reset()
                    if execute_xyz and controller.status == "disarmed":
                        xyz_adapter.reset()
                if pending and not interrupted():
                    try:
                        request = decode(pending.popleft())
                        if not isinstance(request, ActionPreview):
                            raise ValueError("expected an action_preview message")
                    except (ValueError, RecursionError, OverflowError) as exc:
                        ros.logwarn(f"Panda preview: {exc}")
                    else:
                        if not request.execute_xyz:
                            reply, last_preview_sequence = preview_action(
                                controller, preview_adapter, request, recent, last_preview_sequence,
                            )
                        elif execute_xyz and request == xyz_request:
                            last_xyz_message_ns = time.monotonic_ns()
                            reply = None
                        elif execute_xyz:
                            reply, candidate = submit_xyz_action(controller, xyz_adapter, request, recent,
                                                                 arm_sequence, xyz_interrupted)
                            if candidate is not None:
                                xyz_candidate = candidate
                                xyz_request, last_xyz_message_ns = request, time.monotonic_ns()
                        else:
                            reply = None
                        if reply is not None:
                            preview_pub.publish(json.dumps(reply, allow_nan=False))
            state_pub.publish(encode(state))
            shutdown.wait(POLL_S)
    finally:
        try:
            if controller is not None:
                controller.stop()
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
            if (state is None or not state.valid or state.measurement.cartesian_velocity_base is None
                    or not 0 <= now - state.timestamp_ns <= COMMAND_TTL_NS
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
        issue = stationary_issue(state.measurement.joint_velocities_rad_s) if state.valid else None
        detail = f", {issue}" if issue is not None else ""
        raise RuntimeError(
            f"no fresh armed Panda state (last status={state.controller_status}, valid={state.valid}{detail})"
        )
    finally:
        if sub is not None:
            sub.unregister()
        pub.unregister()


def send_gripper(ros, input_type, output_type, position, speed, force):
    """Submit one request to the existing driver and observe its encoder feedback."""
    if any(ros.resolve_name(name) != name for name in (ROBOTIQ_INPUT, ROBOTIQ_OUTPUT)):
        raise ValueError("Robotiq topics cannot be remapped")
    latest, failures = deque(maxlen=1), deque(maxlen=1)

    def receive(message):
        try:
            if (getattr(message, "_connection_header", None) or {}).get("latching") == "1":
                raise ValueError("live Robotiq feedback is required")
            sample = read_robotiq_registers(message)
            registers = sample["registers"]
            if not robotiq_ready(registers):
                raise ValueError(f"Robotiq is not active and fault-free (gACT={registers['gACT']}, "
                                 f"gSTA={registers['gSTA']}, gFLT={registers['gFLT']})")
            if registers["gGTO"] not in (0, 1) or registers["gOBJ"] not in (0, 1, 2, 3):
                raise ValueError("invalid Robotiq action or object status")
        except ValueError as exc:
            failures.append(str(exc))
        else:
            latest.append(sample)

    command = output_type(rACT=1, rGTO=1, rATR=0, rPR=position, rSP=speed, rFR=force)
    sub = ros.Subscriber(ROBOTIQ_INPUT, input_type, receive, queue_size=1)
    pub = None
    try:
        pub = ros.Publisher(ROBOTIQ_OUTPUT, output_type, queue_size=1)
        deadline = time.monotonic() + SEND_WAIT_S
        submitted_ns = None
        checked_publishers = acknowledged = False
        while time.monotonic() < deadline and not ros.is_shutdown():
            if failures:
                raise RuntimeError(failures[0])
            connections = (sub.get_num_connections(), pub.get_num_connections())
            if max(connections) > 1:
                raise RuntimeError("expected one Robotiq feedback publisher and one command subscriber")
            sample = latest[-1] if latest else None
            now = time.monotonic_ns()
            fresh = sample is not None and 0 <= now - sample["host_observed_monotonic_ns"] <= ROBOTIQ_MAX_AGE_NS
            if submitted_ns is not None and (not fresh or connections != (1, 1)):
                raise RuntimeError("Robotiq feedback became stale or disconnected after submission")
            if not fresh or connections != (1, 1):
                time.sleep(POLL_S)
                continue

            registers = sample["registers"]
            actual = registers["gPO"]
            at_target = registers["gOBJ"] == 3 and abs(actual - position) <= ROBOTIQ_POSITION_TOLERANCE
            echo = registers["gGTO"] == 1 and registers["gPR"] == position
            if submitted_ns is None:
                if registers["gGTO"] == 1 and registers["gOBJ"] == 0:
                    raise RuntimeError("Robotiq is already moving")
                if not checked_publishers:
                    code, _, graph = ros.get_master().getSystemState()
                    if code != 1:
                        raise RuntimeError("could not check Robotiq command publishers")
                    if set(dict(graph[0]).get(ROBOTIQ_OUTPUT, ())) - {ros.get_name()}:
                        raise RuntimeError("another publisher owns the Robotiq command topic")
                    checked_publishers = True
                    continue  # Recheck feedback freshness after the Master call.
                if registers["gPR"] == position and at_target:
                    return "already_at_target", actual
                if ros.is_shutdown() or failures:
                    raise RuntimeError("Robotiq submission interrupted")
                submitted_ns = now
                pub.publish(command)
                deadline = time.monotonic() + ROBOTIQ_MOVE_TIMEOUT_S
            elif sample["host_observed_monotonic_ns"] > submitted_ns:
                if echo:
                    acknowledged = True
                    if registers["gOBJ"] in (1, 2):
                        raise RuntimeError(f"Robotiq reported contact at gPO={actual}; target unconfirmed")
                    if at_target:
                        return "completed", actual
                elif acknowledged:
                    raise RuntimeError("Robotiq stopped echoing the submitted position")
            time.sleep(POLL_S)
        if submitted_ns is not None:
            last_position = latest[-1]["registers"]["gPO"]
            raise RuntimeError(f"Robotiq target unconfirmed after submission (last gPO={last_position})")
        raise RuntimeError("no fresh Robotiq feedback and unique command connection before timeout")
    finally:
        sub.unregister()
        if pub is not None:
            pub.unregister()


def register_byte(value):
    try:
        number = int(value)
    except ValueError:
        raise argparse.ArgumentTypeError("expected a register integer from 0 to 255") from None
    if not 0 <= number <= 255:
        raise argparse.ArgumentTypeError("expected a register integer from 0 to 255")
    return number


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    serve = modes.add_parser("serve")
    serve.add_argument("--limits", required=True, type=Path)
    serve.add_argument("--confirm-fci-and-collision-settings", action="store_true", required=True)
    serve.add_argument("--ros-mode", choices=("local", "state-only", "action-xyz"), default="state-only")
    serve.add_argument("--robotiq-feedback", choices=("true", "false"), default="false")
    serve.add_argument("--action-preview-config", help="use the existing ROS Policy YAML for action targets")
    access = modes.add_parser("xyz-access", help="authorize or stop one Policy XYZ move locally")
    operation = access.add_mutually_exclusive_group(required=True)
    operation.add_argument("--authorize-xyz", action="store_true", help="confirm site approval for this XYZ trial")
    operation.add_argument("--stop", action="store_true", help="request a stop and revoke the authorization")
    send = modes.add_parser("send")
    send.add_argument("--target-base-m", type=float, nargs=3, required=True, metavar="M")
    send.add_argument("--arm", action="store_true", help="explicitly request one arm after ROS is ready")
    gripper = modes.add_parser("gripper", help="preview or submit one approved Robotiq position")
    gripper.add_argument("--position", type=register_byte, required=True, metavar="RPR")
    gripper.add_argument("--speed", type=register_byte, required=True, metavar="RSP")
    gripper.add_argument("--force", type=register_byte, required=True, metavar="RFR")
    gripper.add_argument("--execute", action="store_true",
                         help="confirm site approval for these exact values and exclusive driver control")
    args, launch_args = parser.parse_known_args(argv)
    if launch_args and (args.mode != "serve" or any(
        item != "__name:=panda_hardware_controller" and not item.startswith("__log:=") for item in launch_args
    )):
        parser.error("unrecognized arguments: " + " ".join(launch_args))
    try:
        if args.mode == "xyz-access":
            private_directory(XYZ_SOCKET.parent)
            data = b"stop" if args.stop else str(time.monotonic_ns()).encode("ascii")
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
                channel.settimeout(1.0)
                channel.sendto(data, str(XYZ_SOCKET))
            print("Local stop requested" if args.stop else "Local XYZ authorization requested; wait for armed state")
            return 0
        manual_gripper = args.mode == "gripper"
        if manual_gripper and not args.execute:
            print(f"Dry run: Robotiq rPR={args.position}, rSP={args.speed}, rFR={args.force}")
            return 0
        networked = args.mode == "serve" and args.ros_mode != "local"
        execute_xyz = args.mode == "serve" and args.ros_mode == "action-xyz"
        preview_adapter = None
        if args.mode == "serve":
            if args.action_preview_config:
                if not networked:
                    raise ValueError("action preview requires a network ROS mode")
                preview_adapter = load_preview_adapter(Path(args.action_preview_config))
            if execute_xyz and preview_adapter is None:
                raise ValueError("action-xyz requires the existing Policy YAML")
        robotiq_message_type = None
        serve_feedback = args.mode == "serve" and args.robotiq_feedback == "true"
        if manual_gripper or serve_feedback:
            if serve_feedback and not networked:
                raise ValueError("Robotiq feedback requires a network ROS mode")
            try:
                from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_input as robotiq_message_type
                if manual_gripper:
                    from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_output
            except ImportError as exc:
                raise RuntimeError("source the existing Robotiq driver Catkin setup to load its messages") from exc
        check_ros_transport(networked=networked or manual_gripper)
        import rospy
        if manual_gripper:
            rospy.init_node("panda_manual_gripper", argv=[sys.argv[0]], anonymous=True,
                            disable_rosout=True, disable_rostime=True)
            status, actual = send_gripper(rospy, robotiq_message_type, Robotiq2FGripper_robot_output,
                                          args.position, args.speed, args.force)
            print(f"Robotiq {status}: rPR={args.position}, gPO={actual}")
            return 0
        from std_msgs.msg import String

        rospy.init_node("panda_hardware_controller" if args.mode == "serve" else "panda_manual_target",
                        argv=[sys.argv[0], *launch_args], anonymous=args.mode == "send",
                        disable_rosout=True, disable_rostime=True)
        if args.mode == "serve":
            from std_srvs.srv import Trigger, TriggerResponse

            check_names(rospy)
            limits = Limits.load(args.limits)
            address = os.environ.get("PANDA_ROBOT_ADDRESS", "").strip()
            if not address:
                raise ValueError("set PANDA_ROBOT_ADDRESS locally")
            sdk, robot = open_robot(limits, address)
            run_controller(rospy, String, Trigger, TriggerResponse, sdk, robot, limits,
                           state_only=networked, robotiq_message_type=robotiq_message_type,
                           preview_adapter=preview_adapter, execute_xyz=execute_xyz)
        else:
            request_arm = None
            if args.arm:
                from std_srvs.srv import Trigger

                rospy.wait_for_service(ARM, timeout=3)
                request_arm = rospy.ServiceProxy(ARM, Trigger)
            command = send_target(rospy, String, args.target_base_m, request_arm=request_arm)
            print(f"Submitted {command.session_id}/{command.sequence}; see /panda_hardware/receipt and /panda_hardware/result")
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"panda_hardware_controller: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
