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
from dataclasses import asdict, replace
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
    grant = None
    for _ in range(16):
        try:
            data = channel.recv(128)
        except BlockingIOError:
            break
        if data == b"stop":
            stop.set()
            return None
        fields = data.split()
        if arm and len(fields) in (1, 4) and all(field.isdigit() for field in fields):
            stamp, *task = map(int, fields)
            if 0 <= time.monotonic_ns() - stamp < COMMAND_TTL_NS:
                if not task or (task[0] > 0 and all(0 <= value <= 255 for value in task[1:])):
                    grant = task
    return grant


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
        sample = gripper_feedback(message)
        with self.gripper_lock:
            self.gripper_sample = sample

    def _gripper_width(self):
        with self.gripper_lock:
            sample = self.gripper_sample
        if gripper_fresh(sample, time.monotonic_ns()):
            width = (229 - sample["registers"]["gPO"]) / 226 * ROBOTIQ_MAX_WIDTH_M
            return min(ROBOTIQ_MAX_WIDTH_M, max(0.0, width))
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

    def submit(self, wire, interrupted, *, expires_ns=None, allow_stationary=False):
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
            check_translation(actual, commanded, target, self.limits, allow_zero=allow_stationary)
            stationary = error < MIN_OBSERVED_M
            if stationary and not allow_stationary:
                raise ValueError("target is too close to the measured EE for a one-shot motion")
        except (ValueError, RuntimeError) as exc:
            self.log.warning("Panda command refused: %s", exc)
            return self._rejected(command, str(exc), error)
        try:
            motion = None if stationary else make_motion(self.sdk, target, orientation, self.limits)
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
            if stationary:
                return CommandReceipt(self.session_id, time.time_ns(), command.session_id, command.sequence,
                                      True, self.status, tracking_error_m=error)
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
             "xyz_receipt": True, "accepted": False, "gripper_execution_disabled": not request.task,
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
            move_xyz = any(request.action[:3])
            if not move_xyz and not request.task:
                raise ValueError("a nonzero XYZ policy action is required")
            if controller.measurement is None:
                raise ValueError("fresh_state_and_velocity_required")
            candidate = adapter.preview(request.action, measurement=controller.measurement,
                                        commanded_orientation=controller.measurement.commanded_ee_quaternion_base_xyzw,
                                        require_seed_in_bounds=True, allow_stationary=request.task)
            target = candidate.candidate_ee_target_base_m if move_xyz else controller.measurement.ee_position_base_m
            command = RobotCommand(controller.session_id, request.state_sequence, anchor[1].timestamp_ns, COMMAND_TTL_NS,
                                   target, candidate.candidate_ee_quaternion_base_xyzw)
        except ValueError as exc:
            reply["rejection_reason"] = str(exc)
        else:
            receipt = controller.submit(encode(command), interrupted, expires_ns=anchor[0] + ACTION_PREVIEW_TTL_NS,
                                        allow_stationary=request.task)
            reply.update(accepted=receipt.accepted, rejection_reason=receipt.reason, command_sequence=command.sequence,
                         target_ee_position_base_m=command.target_ee_position_base_m,
                         target_tcp_world_m=candidate.accumulated_target_world_m)
            if receipt.accepted:
                return reply, candidate
        if controller.status == "armed":
            controller.status = "disarmed"  # An eligible submission consumes the local authorization even on refusal.
    return reply, None


def run_controller(ros, string_type, trigger_type, trigger_response, sdk, robot, limits, *,
                   state_only=True, robotiq_message_type=None, preview_adapter=None, execute_xyz=False,
                   robotiq_output_type=None):
    check_names(ros)
    execute_task = robotiq_output_type is not None
    if preview_adapter is not None and not state_only:
        raise ValueError("action preview requires state-only mode")
    if execute_xyz and (not state_only or preview_adapter is None):
        raise ValueError("XYZ execution requires the network preview interface")
    if execute_task and (not execute_xyz or robotiq_message_type is None):
        raise ValueError("SAC task mode requires Robotiq input and output")
    pending = deque(maxlen=1)
    arm, stop, shutdown = threading.Event(), threading.Event(), threading.Event()
    resources = []
    controller = None
    xyz_channel = xyz_candidate = xyz_request = None
    arm_sequence = last_xyz_message_ns = 0
    task_settings = gripper = arm_result = None
    task_remaining = 0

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

        def finish_step(result):
            nonlocal xyz_candidate, task_settings
            if xyz_candidate is not None:
                if result.status == "completed":
                    xyz_adapter.accept(xyz_candidate)
                xyz_candidate = None
            publishers[-1].publish(encode(result))
            if execute_task:
                if result.status == "completed" and task_remaining:
                    arm.set()
                else:
                    task_settings = None

        def publish_result(result):
            nonlocal gripper, arm_result
            if execute_task and result.status == "completed":
                arm_result = result
                gripper = gripper_move(ros, gripper_sub, gripper_pub, lambda: controller.gripper_sample,
                                       robotiq_output_type, xyz_candidate.candidate_robotiq_rpr,
                                       *task_settings, task=True)
            else:
                finish_step(result)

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
            gripper_sub = ros.Subscriber(
                ROBOTIQ_INPUT, robotiq_message_type, controller.receive_gripper, queue_size=1,
            )
            resources.append(gripper_sub.unregister)
        if execute_task:
            check_gripper_topics(ros)
            gripper_pub = ros.Publisher(ROBOTIQ_OUTPUT, robotiq_output_type, queue_size=1)
            resources.append(gripper_pub.unregister)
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
            grant = None
            if xyz_channel is not None:
                grant = poll_xyz_access(xyz_channel, controller.status == "disarmed" and task_settings is None, stop)
                if grant is not None and bool(grant) == execute_task:
                    arm.set()
            if stop.is_set():
                controller.stop()
                arm.clear()
                stop.clear()
            controller.read()
            if execute_xyz and (controller.status == "moving" or (task_settings is not None and xyz_request is not None)) and (
                    preview_sub.get_num_connections() != 1
                    or time.monotonic_ns() - last_xyz_message_ns >= XYZ_HEARTBEAT_TIMEOUT_NS):
                controller.stop("xyz_action_sender_disconnected")
            if task_settings is not None and controller.status in ("armed", "moving") and (
                    controller.measurement is None or controller.measurement.gripper_width_m is None
                    or gripper_pub.get_num_connections() != 1 or gripper_sub.get_num_connections() != 1):
                controller.stop("robotiq_feedback_unavailable")
            if gripper is not None:
                if controller.status == "disarmed" and controller.measurement is None:
                    controller.stop("backend_state_failed")
                try:
                    if not interrupted() and controller.status == "disarmed":
                        check_motion_safety(controller.sample, controller.raw, limits)
                        next(gripper)
                    else:
                        gripper.close()
                        finish_step(replace(arm_result, status="failed" if controller.fault_reason else "stopped",
                                            reason=controller.fault_reason or "stop_requested"))
                        gripper = None
                except StopIteration as finished:
                    status, actual = finished.value
                    finish_step(replace(arm_result, timestamp_ns=time.time_ns(), gripper_status=status,
                                        gripper_gpo=actual))
                    gripper = None
                except (ValueError, RuntimeError) as exc:
                    gripper.close()
                    controller.log.warning("Robotiq task step failed: %s", exc)
                    controller.stop("robotiq_step_failed")
                    finish_step(replace(arm_result, status="failed", reason=controller.fault_reason))
                    gripper = None
            if execute_task and controller.status in ("fault", "stopped"):
                task_settings = None
                arm.clear()
            if (not state_only or execute_xyz) and not interrupted():
                controller.supervise()
                if arm.is_set():
                    arm.clear()
                    if execute_task and task_settings is None:
                        try:
                            check_gripper_owner(ros)
                            sample = controller.gripper_sample
                            if (not gripper_fresh(sample, time.monotonic_ns())
                                    or gripper_pub.get_num_connections() != 1 or gripper_sub.get_num_connections() != 1
                                    or (sample["registers"]["gGTO"] == 1 and sample["registers"]["gOBJ"] == 0)):
                                raise RuntimeError("task requires one ready, stationary Robotiq driver")
                        except Exception as exc:
                            ros.logwarn(f"Panda task refused: {exc}")
                            continue
                        if xyz_interrupted():
                            continue
                        task_remaining, *task_settings = grant
                        xyz_request = None
                        xyz_adapter.reset()
                    issue = controller.arm()
                    if issue is not None:
                        ros.logwarn(f"Panda arm refused: {issue}")
                        task_settings = None
                    elif execute_xyz:
                        arm_sequence = controller.sequence
                        # The sample read on this tick predates the grant. Publish armed with the next sample.
                        shutdown.wait(POLL_S)
                        continue
                elif not state_only and pending:
                    publishers[1].publish(encode(controller.submit(pending.popleft(), interrupted)))
                elif execute_task and controller.status == "disarmed" and gripper is None:
                    task_settings = None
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
                        elif execute_xyz and request.task == execute_task and (not execute_task or task_settings):
                            reply, candidate = submit_xyz_action(controller, xyz_adapter, request, recent,
                                                                 arm_sequence, xyz_interrupted)
                            if candidate is not None:
                                xyz_candidate = candidate
                                xyz_request, last_xyz_message_ns = request, time.monotonic_ns()
                                if execute_task:
                                    task_remaining -= 1
                                    reply.update(task_steps_remaining=task_remaining,
                                                 target_robotiq_rpr=candidate.candidate_robotiq_rpr)
                                    if controller.status != "moving":
                                        publish_result(MotionResult(controller.session_id, request.state_sequence,
                                                                    time.time_ns(), "completed"))
                            elif execute_task and controller.status == "disarmed" and gripper is None:
                                task_settings = None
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
            try:
                if gripper is not None:
                    gripper.close()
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


def gripper_feedback(message):
    try:
        if (getattr(message, "_connection_header", None) or {}).get("latching") == "1":
            raise ValueError("live Robotiq feedback is required")
        sample = read_robotiq_registers(message)
        registers = sample["registers"]
        if not robotiq_ready(registers):
            sample["problem"] = (f"Robotiq is not active and fault-free (gACT={registers['gACT']}, "
                                 f"gSTA={registers['gSTA']}, gFLT={registers['gFLT']})")
        elif registers["gGTO"] not in (0, 1) or registers["gOBJ"] not in (0, 1, 2, 3):
            sample["problem"] = "invalid Robotiq action or object status"
        return sample
    except ValueError as exc:
        return str(exc)


def gripper_problem(sample):
    return sample.get("problem") if isinstance(sample, dict) else sample


def gripper_fresh(sample, now):
    return isinstance(sample, dict) and not sample.get("problem") and (
        0 <= now - sample["host_observed_monotonic_ns"] <= ROBOTIQ_MAX_AGE_NS
    )


def check_gripper_topics(ros):
    if any(ros.resolve_name(name) != name for name in (ROBOTIQ_INPUT, ROBOTIQ_OUTPUT)):
        raise ValueError("Robotiq topics cannot be remapped")


def check_gripper_owner(ros):
    code, _, graph = ros.get_master().getSystemState()
    if code != 1:
        raise RuntimeError("could not check Robotiq command publishers")
    if set(dict(graph[0]).get(ROBOTIQ_OUTPUT, ())) - {ros.get_name()}:
        raise RuntimeError("another publisher owns the Robotiq command topic")


def gripper_move(ros, sub, pub, feedback, output_type, position, speed, force, *, task=False):
    """Advance the existing Robotiq request and feedback checks without blocking the controller tick."""
    command = output_type(rACT=1, rGTO=1, rATR=0, rPR=position, rSP=speed, rFR=force)
    deadline = time.monotonic() + SEND_WAIT_S
    submitted_ns = None
    checked_publishers = task  # Task mode checks ownership before granting motion.
    acknowledged = settled = False
    try:
        while time.monotonic() < deadline and not ros.is_shutdown():
            sample = feedback()
            problem = gripper_problem(sample)
            if problem is not None:
                raise RuntimeError(problem)
            connections = (sub.get_num_connections(), pub.get_num_connections())
            if max(connections) > 1:
                raise RuntimeError("expected one Robotiq feedback publisher and one command subscriber")
            now = time.monotonic_ns()
            if not gripper_fresh(sample, now) or connections != (1, 1):
                if submitted_ns is not None:
                    raise RuntimeError("Robotiq feedback became stale or disconnected after submission")
                yield
                continue

            registers = sample["registers"]
            actual = registers["gPO"]
            at_target = registers["gOBJ"] == 3 and abs(actual - position) <= ROBOTIQ_POSITION_TOLERANCE
            echo = registers["gGTO"] == 1 and registers["gPR"] == position
            grasp_contact = task and echo and registers["gOBJ"] == 2 and actual <= position
            if submitted_ns is None:
                if registers["gGTO"] == 1 and registers["gOBJ"] == 0:
                    raise RuntimeError("Robotiq is already moving")
                if not checked_publishers:
                    check_gripper_owner(ros)
                    checked_publishers = True
                    continue  # Recheck feedback freshness after the Master call.
                if grasp_contact or (registers["gPR"] == position and at_target):
                    return ("closing_contact" if grasp_contact else "already_at_target"), actual
                if ros.is_shutdown() or gripper_problem(feedback()) is not None:
                    raise RuntimeError("Robotiq submission interrupted")
                submitted_ns = now
                pub.publish(command)
                deadline = time.monotonic() + ROBOTIQ_MOVE_TIMEOUT_S
            elif sample["host_observed_monotonic_ns"] > submitted_ns:
                if echo:
                    acknowledged = True
                    if grasp_contact or at_target:
                        settled = True
                        return ("closing_contact" if grasp_contact else "completed"), actual
                    if registers["gOBJ"] in (1, 2):
                        raise RuntimeError(f"Robotiq reported contact at gPO={actual}; target unconfirmed")
                elif acknowledged:
                    raise RuntimeError("Robotiq stopped echoing the submitted position")
            yield
        if submitted_ns is not None:
            raise RuntimeError(f"Robotiq target unconfirmed after submission (last gPO={actual})")
        raise RuntimeError("no fresh Robotiq feedback and unique command connection before timeout")
    finally:
        if task and submitted_ns is not None and not settled:
            # Preserve activation, including when feedback reports that the gripper was deactivated.
            sample = feedback()
            activation = sample["registers"]["gACT"] if isinstance(sample, dict) else 1
            try:
                if activation == 1:
                    pub.publish(output_type(rACT=1, rGTO=0, rATR=0, rPR=position, rSP=speed, rFR=force))
            except Exception as exc:
                ros.logwarn(f"Robotiq stop could not be published: {exc}")


def send_gripper(ros, input_type, output_type, position, speed, force):
    check_gripper_topics(ros)
    latest = None

    def receive(message):
        nonlocal latest
        if gripper_problem(latest) is None:
            latest = gripper_feedback(message)

    sub = ros.Subscriber(ROBOTIQ_INPUT, input_type, receive, queue_size=1)
    pub = None
    try:
        pub = ros.Publisher(ROBOTIQ_OUTPUT, output_type, queue_size=1)
        move = gripper_move(ros, sub, pub, lambda: latest, output_type, position, speed, force)
        try:
            while True:
                next(move)
                time.sleep(POLL_S)
        except StopIteration as finished:
            return finished.value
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
    serve.add_argument("--ros-mode", choices=("local", "state-only", "action-xyz", "action-task"), default="state-only")
    serve.add_argument("--robotiq-feedback", choices=("true", "false"), default="false")
    serve.add_argument("--action-preview-config", help="use the existing ROS Policy YAML for action targets")
    access = modes.add_parser("xyz-access", help="authorize or stop Policy execution locally")
    operation = access.add_mutually_exclusive_group(required=True)
    operation.add_argument("--authorize-xyz", action="store_true", help="confirm site approval for this XYZ trial")
    operation.add_argument("--authorize-task", type=int, nargs=3, metavar=("STEPS", "SPEED", "FORCE"),
                           help="authorize one bounded 4D task with approved Robotiq byte settings")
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
            task = args.authorize_task or []
            if task and (task[0] <= 0 or any(not 0 <= value <= 255 for value in task[1:])):
                parser.error("task needs positive STEPS and SPEED/FORCE bytes in [0, 255]")
            data = b"stop" if args.stop else " ".join(map(str, [time.monotonic_ns(), *task])).encode("ascii")
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
                channel.settimeout(1.0)
                channel.sendto(data, str(XYZ_SOCKET))
            print("Local stop requested" if args.stop else "Local Policy authorization requested; wait for armed state")
            return 0
        manual_gripper = args.mode == "gripper"
        if manual_gripper and not args.execute:
            print(f"Dry run: Robotiq rPR={args.position}, rSP={args.speed}, rFR={args.force}")
            return 0
        networked = args.mode == "serve" and args.ros_mode != "local"
        execute_task = args.mode == "serve" and args.ros_mode == "action-task"
        execute_xyz = execute_task or (args.mode == "serve" and args.ros_mode == "action-xyz")
        preview_adapter = None
        if args.mode == "serve":
            if args.action_preview_config:
                if not networked:
                    raise ValueError("action preview requires a network ROS mode")
                preview_adapter = load_preview_adapter(Path(args.action_preview_config))
            if execute_xyz and preview_adapter is None:
                raise ValueError("Policy execution requires the existing Policy YAML")
        robotiq_message_type = robotiq_output_type = None
        serve_feedback = execute_task or (args.mode == "serve" and args.robotiq_feedback == "true")
        if manual_gripper or serve_feedback:
            if serve_feedback and not networked:
                raise ValueError("Robotiq feedback requires a network ROS mode")
            try:
                from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_input as robotiq_message_type
                if manual_gripper or execute_task:
                    from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_output as robotiq_output_type
            except ImportError as exc:
                raise RuntimeError("source the existing Robotiq driver Catkin setup to load its messages") from exc
        check_ros_transport(networked=networked or manual_gripper)
        import rospy
        if manual_gripper:
            rospy.init_node("panda_manual_gripper", argv=[sys.argv[0]], anonymous=True,
                            disable_rosout=True, disable_rostime=True)
            status, actual = send_gripper(rospy, robotiq_message_type, robotiq_output_type,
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
                           preview_adapter=preview_adapter, execute_xyz=execute_xyz,
                           robotiq_output_type=robotiq_output_type)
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
