#!/usr/bin/env python3
"""Franky ROS1 endpoint for local one-shot motion, telemetry and action previews."""

import argparse
import errno
import hashlib
import ipaddress
import json
import logging
import math
import os
import socket
import sys
import tempfile
import threading
import time
import uuid
from collections import deque
from contextlib import contextmanager, suppress
from copy import deepcopy
from dataclasses import asdict, replace
from enum import Enum
from pathlib import Path
from urllib.parse import urlparse

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.control_protocol import (
    ACTION_PREVIEW_RESULT_TOPIC, ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_TTL_NS, HARDWARE_RESULT_TOPIC, HARDWARE_STATE_TOPIC,
    PUSH_TASK, REACH_TASK, LAB_REACH_TASK, REACH_TASKS,
    ActionPreview, CommandReceipt, MotionResult, RobotCommand, RobotMeasurement, RobotState, decode, encode,
    finite_vector, unit_quaternion,
)
from panda_deployment.cartesian_home import HOME, MA_START, check_pose
from panda_deployment.reach_warnings import EventLog
from panda_deployment.task_progress import TaskProgress
from panda_deployment.diagnostics import EpisodeDiagnostics, configuration_summary, log_motion_event
from panda_deployment.episode_reset import RESET_ORIENTATION_TOLERANCE_RAD, VALIDATOR_TIMEOUT_S, ResetPlan, ResetState
from panda_deployment.franky_motion import (
    Limits, MIN_OBSERVED_M, POLL_S, STOP_WAIT_S, check_motion_safety, check_robot_interlocks,
    check_motion_envelope, ee_distances, check_sample_timing, check_translation, commanded_pose, landing_tolerance_m, open_robot,
    cartesian_motion, check_reach_target, validate_cartesian_target,
    orientation_error, planner_at_rest, planner_start, stationary_issue, stop_motion,
)
from panda_deployment.franky_readonly import FrankyReadOnlyBackend, read_robotiq_registers
from panda_deployment.perception.transforms import transform_point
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
LAB_REST_SAMPLES = 3
LAB_START_PEAK_RAD_S = .007
LAB_REST_WAIT_NS = 125_000_000
ARM_WINDOW_NS = 10_000_000_000
COMMAND_TTL_NS = 1_000_000_000
SEND_WAIT_S = 3.0
MOTION_TEST_RSP = 255
MOTION_TEST_RFR = 5
XYZ_SOCKET = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}") / "panda-action-xyz.sock"
XYZ_HEARTBEAT_TIMEOUT_NS = 500_000_000
TASK_HZ = 8.0
GRIPPER_PERIOD_NS = 125_000_000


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
    if config.get("task") == LAB_REACH_TASK:
        from panda_deployment.policy import check_lab_reach_frames
        check_lab_reach_frames(config)
    state = config["robot_state"]
    if (state["source"] != "ros1" or state["frame"] != "robot_base" or state["tcp_reference"] != "ee_proxy"
            or state.get("topic", STATE) != STATE):
        raise ValueError("action preview requires the hardware ROS policy YAML with the existing EE-to-TCP offset")
    ee_from_tcp = np.eye(4)
    ee_from_tcp[:3, 3] = finite_vector(state.get("tcp_offset_ee_m"), 3, "robot_state.tcp_offset_ee_m")
    # The remote actor does not send its goal. Only label a local, optional reference.
    goal = config.get("goal")
    reference = None
    if config.get("task") in REACH_TASKS and isinstance(goal, dict) and goal.get("frame") == "policy_world":
        try:
            reference = finite_vector(goal.get("position_m"), 3, "diagnostic goal")
        except (ValueError, TypeError, OverflowError):
            pass
    return ActionAdapter(config["calibration"]["T_policy_world_base"], ee_from_tcp=ee_from_tcp,
                         policy_task=config.get("task", PUSH_TASK), diagnostic_goal_world_m=reference)


def validate_lab_start(limits):
    """Admission checks for the current pose, without planning a reset."""
    if not limits.contains(HOME):
        raise ValueError(f"MA Home EE {HOME} outside task workspace {limits.workspace_min}..{limits.workspace_max}")
    if limits.measured_ee_speed_limit_m_s is None:
        raise ValueError("lab-v3 requires explicit measured_ee_speed_limit_m_s")
    if MA_START.home_tolerance_m > limits.tracking_error_limit_m:
        raise ValueError("lab-v3 start tolerance exceeds tracking error limit")


def within_ttl(now_ns, stamp_ns, ttl_ns):
    """Caller supplies both stamps from the same clock. Upper endpoint is exclusive."""
    return 0 <= now_ns - stamp_ns < ttl_ns


def poll_xyz_access(channel, arm, stop, *, grant_after_ns=0, reset=None, reset_digest=None, preview_reset=None, confirm_reset=None):
    grant = None
    for _ in range(16):
        try:
            data, address = channel.recvfrom(128)
        except BlockingIOError:
            break
        if data == b"stop":
            stop.set()
            return None
        fields = data.split()
        if preview_reset is not None and address and len(fields) == 2 and fields[0] == b"preview-reset":
            preview_reset(address, fields[1])
            continue
        if confirm_reset is not None and address and len(fields) == 3 and fields[0] == b"confirm-reset":
            stamp = int(fields[1]) if fields[1].isdigit() else 0
            if stamp and within_ttl(time.monotonic_ns(), stamp, COMMAND_TTL_NS):
                confirm_reset(address, stamp, fields[2])
            continue
        if reset is not None and len(fields) == 3 and fields[0] == b"reset":
            stamp = int(fields[1]) if fields[1].isdigit() else 0
            if stamp and within_ttl(time.monotonic_ns(), stamp, COMMAND_TTL_NS):
                if fields[2] != reset_digest:
                    logging.getLogger("rosout.panda_hardware").warning("Episode reset refused: route digest mismatch")
                    continue
                reset(stamp)
            continue
        if arm and len(fields) in (1, 4) and all(field.isdigit() for field in fields):
            stamp, *task = map(int, fields)
            if stamp > grant_after_ns and within_ttl(time.monotonic_ns(), stamp, COMMAND_TTL_NS):
                if not task or (task[0] > 0 and all(0 <= value <= 255 for value in task[1:])):
                    grant = task
    return grant


class ExecutionMode(Enum):
    LOCAL = "local"
    STATE_ONLY = "state-only"
    PREVIEW = "preview"
    XYZ = "action-xyz"
    TASK = "action-task"


def execution_mode(state_only, preview, execute_xyz, execute_task):
    if execute_task:
        return ExecutionMode.TASK
    if execute_xyz:
        return ExecutionMode.XYZ
    if preview:
        return ExecutionMode.PREVIEW
    return ExecutionMode.STATE_ONLY if state_only else ExecutionMode.LOCAL


class Controller:
    """The ROS loop owns the SDK and all motion transitions."""

    def __init__(self, sdk, robot, limits, publish_result, *, stop_gripper=None, mode=None):
        self.sdk = sdk
        self.robot = robot
        self.limits = limits
        self.publish_result = publish_result
        self.stop_gripper = stop_gripper
        # Older direct callers only supply the task callback. The ROS entry sets the mode explicitly.
        self.mode = mode or (ExecutionMode.TASK if stop_gripper is not None else ExecutionMode.LOCAL)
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
        self.submitted_target_ee_base_m = None
        self.joined = False
        self.finishing_task = False
        self.final_idle_confirmed = False
        self.resetting = False
        self.diagnostics = EpisodeDiagnostics()
        self.commanded_position = None
        self.rest_samples = deque(maxlen=LAB_REST_SAMPLES)
        self.rest_deadline = None
        self.rest_issue = None

    @property
    def streaming(self):
        return self.mode is ExecutionMode.TASK and not self.resetting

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
        previous, previous_commanded = self.sample, self.commanded_position
        self.sample = self.measurement = self.commanded_position = None
        reason = "backend_state_failed"
        try:
            sample = self.reader.read_state()
            reason = "invalid_or_stale_robot_state"
            check_sample_timing(sample, previous, self.limits)
            reason = "backend_state_failed"
            self.commanded_position, orientation = commanded_pose(self.raw)
            velocity = sample.estimated_cartesian_velocity_base if previous is not None else None
            self.measurement = RobotMeasurement(
                sample.host_observed_unix_ns, sample.ee_position_base_m, sample.ee_quaternion_base_xyzw,
                sample.joint_positions_rad, sample.joint_velocities_rad_s,
                None if velocity is None else velocity.linear_m_s + velocity.angular_rad_s, self._gripper_width(),
                robot_mode=sample.robot_mode, commanded_ee_quaternion_base_xyzw=orientation,
            )
            self.sample = sample
            if self.diagnostics.open and self.diagnostics.policy in REACH_TASKS:
                self.diagnostics.observe_command(previous_commanded, previous, sample,
                                                 self.limits.measured_ee_speed_warning_m_s)
        except Exception as exc:
            self.diagnostics.fail(reason, exc)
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

    def _rest_issue(self):
        if not planner_at_rest(self.raw, self.sample):
            return "commanded Cartesian velocity or acceleration not at rest"
        return stationary_issue(self.sample.joint_velocities_rad_s, limit=LAB_START_PEAK_RAD_S)

    def _record_rest(self):
        issue = self._rest_issue()
        if issue:
            self.rest_issue = issue
            self.rest_samples.clear()
            return
        strict_issue = stationary_issue(self.sample.joint_velocities_rad_s)
        self.rest_samples.append(strict_issue is None)
        if strict_issue:
            self.rest_issue = strict_issue

    def _rest_confirmed(self):
        # Allow one transient only. Require a strict final sample before submission.
        return (len(self.rest_samples) == LAB_REST_SAMPLES and self.rest_samples[-1]
                and self.rest_samples.count(False) <= 1)

    def waiting_for_rest(self, now):
        # Keep polling the normal loop, including stop, interlocks and action TTL.
        if self._rest_confirmed():
            return False
        if self.rest_deadline is None:
            self.rest_deadline = now + LAB_REST_WAIT_NS
        return now < self.rest_deadline

    def _admission_issue(self, policy=None):
        if self.measurement is None or self.measurement.cartesian_velocity_base is None:
            return "fresh_state_and_velocity_required"
        try:
            check_sample_timing(self.sample, None, self.limits)
            check_motion_safety(self.sample, self.raw, self.limits)
            if policy == LAB_REACH_TASK:
                validate_lab_start(self.limits)
                cmd, quat = check_pose(self.sample, self.raw, self.limits, MA_START)
                if not MA_START.at_home(self.sample, cmd, quat):
                    return "lab_reach_not_at_home"
                issue = self._rest_issue()
                if self.status == "armed" and self.rest_deadline is not None and time.monotonic_ns() >= self.rest_deadline:
                    issue = issue or self.rest_issue or "stationary confirmation timed out"
                if issue or (self.status == "armed" and not self._rest_confirmed()):
                    self.rest_issue = issue or self.rest_issue or "insufficient consecutive stationary samples"
                    return "lab_reach_not_stationary"
                grip = self.gripper_sample
                if (not gripper_fresh(grip, time.monotonic_ns())
                        or grip["registers"]["gPO"] > ROBOTIQ_POSITION_TOLERANCE):
                    return "lab_reach_gripper_not_open"
        except (ValueError, RuntimeError) as exc:
            return str(exc)
        if not self.streaming:
            return stationary_issue(self.sample.joint_velocities_rad_s)
        return None

    def arm(self, *, policy=None, steps=None):
        if self.status != "disarmed":
            return f"controller_{self.status}"
        issue = self._admission_issue(policy)
        if issue is not None:
            return issue
        if self.streaming:
            try:
                if not self.robot.poll_motion():
                    return "backend_motion_active"
            except Exception:
                self.log.exception("Franky motion status check failed before task arm")
                self.stop("backend_motion_check_failed")
                return self.fault_reason
        self.armed_at_ns = time.time_ns()
        self.arm_until_ns = time.monotonic_ns() + ARM_WINDOW_NS
        self.arm_position = self.sample.ee_position_base_m
        self.submitted_target_ee_base_m = None
        self.rest_samples.clear()
        self.rest_deadline = self.rest_issue = None
        if policy == LAB_REACH_TASK:
            self._record_rest()
        self.status = "armed"
        mode = "reset" if self.resetting else self.mode.value
        self.diagnostics.begin(self.session_id, self.arm_until_ns - ARM_WINDOW_NS, mode, policy, steps,
                               self.arm_position)
        return None

    def _rejected(self, command, reason, error=None, *, category=None):
        if self.diagnostics.open:
            self.diagnostics.reject(reason, category)
            if self.status == "disarmed":
                self.diagnostics.fail("command_rejected", reason)
                self._summary("submission", reason)
        return CommandReceipt(self.session_id, time.time_ns(),
                              None if command is None else command.session_id,
                              None if command is None else command.sequence,
                              False, self.status, reason, error)

    def _command_issue(self, command, updating):
        """Consume sequence and timestamp at their respective protocol gates."""
        if self.finishing_task:
            return "task_finishing"
        if self.status != "armed" and not updating:
            return self.fault_reason or f"controller_{self.status}"
        if command.session_id != self.session_id:
            return "session_mismatch"
        if command.sequence <= self.last_command_sequence:
            return "duplicate_or_out_of_order_command"
        self.last_command_sequence = command.sequence
        if command.valid_for_ns > COMMAND_TTL_NS:
            return "command_validity_limit"
        if not within_ttl(time.time_ns(), command.timestamp_ns, command.valid_for_ns):
            return "expired_or_future_command"
        if command.timestamp_ns < self.armed_at_ns:
            return "command_predates_arm"
        if command.timestamp_ns <= self.last_command_timestamp:
            return "out_of_order_command_timestamp"
        self.last_command_timestamp = command.timestamp_ns
        if command.target_gripper_width_m is not None:
            return "gripper_mapping_unverified"
        return None

    def submit(self, wire, interrupted, *, expires_ns=None, advance=True, finish_task=False, policy_task=None):
        try:
            command = decode(wire)
            if not isinstance(command, RobotCommand):
                raise ValueError("expected robot_command")
        except (ValueError, RecursionError, OverflowError):
            return self._rejected(None, "invalid_command")
        stream = self.streaming
        self.diagnostics.request(command.sequence, command.target_ee_position_base_m,
                                 self.diagnostics.anchor if stream or self.mode == ExecutionMode.XYZ else None)
        updating = stream and self.status == "moving"
        issue = self._command_issue(command, updating)
        if issue is not None:
            return self._rejected(command, issue)

        # A safety refusal consumes this one-shot authorization.
        if not updating:
            if not stream:
                self.status = "disarmed"
            # Reset arms and submits synchronously on the same validated sample.
            if not self.resetting:
                issue = self._admission_issue(policy_task)
                if issue is not None:
                    if issue == "lab_reach_not_stationary":
                        self.diagnostics.failed_check = self.rest_issue
                        self.log.warning("Reach start refused: %s", self.rest_issue)
                        return self._rejected(command, issue, category="start_not_stationary")
                    self.log.warning("Panda command refused: %s", issue)
                    return self._rejected(command, issue, category="hardware_fault")
        actual = self.sample.ee_position_base_m
        target = command.target_ee_position_base_m
        reach_stream = stream and policy_task in REACH_TASKS
        requested_distance = math.dist(actual, target)
        try:
            validate_cartesian_target(
                self.raw, self.sample, command, self.limits, origin=self.arm_position,
                updating=updating, stream=stream, reach_stream=reach_stream,
                requested_distance=requested_distance,
            )
        except (ValueError, RuntimeError) as exc:
            reason = str(exc)
            self.diagnostics.failed_check = reason
            # Preserve the public receipt reasons for these subsets of a failed check.
            if not self.limits.contains(target):
                reason = "target_outside_workspace"
            elif not reach_stream and requested_distance > self.limits.target_error_limit_m:
                reason = "target_step_limit"
            self.log.warning("Panda command refused: %s", reason)
            return self._rejected(command, reason, requested_distance if math.isfinite(requested_distance) else None)
        try:
            motion = cartesian_motion(self.sdk, target, command.target_ee_quaternion_base_xyzw,
                                      self.limits.dynamics, hold=stream and not finish_task) if advance else None
            if interrupted():
                return self._rejected(command, "stop_requested", requested_distance)
            now = time.monotonic_ns()
            if not updating and now >= self.arm_until_ns:
                return self._rejected(command, "arm_window_expired", requested_distance)
            if ((expires_ns is not None and now >= expires_ns)
                    or not within_ttl(time.time_ns(), command.timestamp_ns, command.valid_for_ns)):
                return self._rejected(command, "expired_or_future_command", requested_distance)
            if now - self.sample.host_observed_monotonic_ns > self.limits.state_age_ns:
                return self._rejected(command, "invalid_or_stale_robot_state", requested_distance)
            if not updating:
                self.start, self.joined = self.sample, True
                self.deadline_ns = now + int(self.limits.timeout * 1e9)
                self.diagnostics.motion_start = now
                self.diagnostics.motion_deadline = self.deadline_ns
            if motion is not None:
                self.joined = False
                self.robot.move(motion, asynchronous=True)
                self.submitted_target_ee_base_m = target
            if finish_task:
                self.finishing_task = True
                self.final_idle_confirmed = False
                self.deadline_ns = min(self.deadline_ns, now + int(STOP_WAIT_S * 1e9))
                self.diagnostics.final_deadline = self.deadline_ns
                self.diagnostics.final_submitted = motion is not None
                self.log_termination("final_target", sequence=command.sequence, target_ee_base_m=target)
        except Exception as exc:
            if not self.joined and self.command is None:
                self.command = command  # The SDK may have started before raising.
            self.diagnostics.reject("backend_apply_failed")
            self.diagnostics.fail("backend_apply_failed", exc, sdk=True)
            self.log_termination("sdk_submission_error", level=logging.ERROR, sdk_error=repr(exc))
            try:
                self.stop("backend_apply_failed")
            finally:
                self.log.exception("Franky motion submission failed")
            return self._rejected(command, self.fault_reason, requested_distance)
        self.command, self.status = command, "moving"
        self.diagnostics.accept(now, advance)
        # Legacy wire field is M-to-T at admission. M-to-C is logged separately.
        return CommandReceipt(self.session_id, time.time_ns(), command.session_id, command.sequence,
                              True, self.status, tracking_error_m=requested_distance)

    def log_termination(self, phase, *, sample=None, level=logging.INFO, **details):
        sample = sample if sample is not None else self.sample
        log_motion_event(self.log, phase, sample, self.raw, level, details)

    def poll_motion(self):
        try:
            self.joined = self.robot.poll_motion()
        except Exception as exc:
            # Franky 0.9.1 joins the terminated thread before rethrowing its stored exception.
            self.joined = True
            self.diagnostics.fail("sdk_motion_error", exc, sdk=True)
            self.log_termination("sdk_motion_error", level=logging.ERROR, sdk_error=repr(exc))
            raise

    def _supervise_active(self, stream, policy_task):
        """Check motion before polling. Only a completed one-shot needs landing evaluation."""
        actual = self.sample.ee_position_base_m
        check_motion_safety(self.sample, self.raw, self.limits,
                            active=not stream or not self.joined or self.finishing_task)
        if stream and policy_task in REACH_TASKS:
            commanded, _ = commanded_pose(self.raw)
            tracking_error = math.dist(actual, commanded)
            if tracking_error > self.limits.tracking_error_limit_m:
                self.log.warning("Reach measured-to-commanded EE tracking error %.6g exceeds %.6g m",
                                 tracking_error, self.limits.tracking_error_limit_m)
                self.diagnostics.fail("tracking_error_limit", "measured_to_commanded_ee_m > tracking_error_limit_m")
                self.stop("tracking_error_limit")
                return
        target = self.command.target_ee_position_base_m
        if stream and policy_task in REACH_TASKS:
            # Capture the offending sample even if the existing envelope check stops the stream.
            self.diagnostics.reversal_sample(math.dist(actual, target))
        active_distance = check_motion_envelope(self.sample, self.start, target, self.limits, stream=stream)

        if not self.joined:
            self.poll_motion()
            if self.joined and stream and not self.finishing_task:
                raise RuntimeError("Franky ended the streaming motion unexpectedly")
            # Confirm the endpoint using a state sample read after the SDK finished.
            if not stream:
                return
        elif stream and self.finishing_task:
            self.final_idle_confirmed = self.sample.robot_mode == "Idle"
        if stream:
            if policy_task in REACH_TASKS:
                self.diagnostics.observe_motion(self.sample.host_observed_monotonic_ns, tracking_error,
                                                active_distance, target, self.limits)
            return
        if self.sample.robot_mode != "Idle":
            return  # The motion deadline also bounds waiting for Idle.
        return active_distance

    def supervise(self, *, policy_task=None, reset_waypoint=None, reset_landing_tolerance_m=None):
        if self.status not in ("armed", "moving"):
            return
        now = time.monotonic_ns()
        if self.status == "armed" and now >= self.arm_until_ns:
            self.status = "disarmed"
            self._summary("authorization", "arm_window_expired")
            return
        if self.status == "moving" and now >= self.deadline_ns:
            fault = ("controlled_stop_not_stationary" if self.finishing_task and self.joined
                     else "motion_completion_timeout")
            phase = "idle_confirmation_timeout" if self.joined else "motion_completion_timeout"
            if self.finishing_task:
                self.diagnostics.final_timeout_phase = (
                    "await_motion" if not self.joined else
                    "await_post_join_idle" if not self.final_idle_confirmed else "idle_observed_before_deadline"
                )
            self.log_termination(phase, level=logging.WARNING)
            self.diagnostics.fail(fault, phase)
            self.stop(fault)
            return
        try:
            actual = self.sample.ee_position_base_m
            stream = self.streaming
            if self.status == "armed":
                if self.limits.measured_ee_speed_warning_m_s is not None:
                    check_motion_safety(self.sample, self.raw, self.limits, active=not stream)
                else:
                    check_robot_interlocks(self.sample, self.raw, self.limits, active=not stream)
                if policy_task == LAB_REACH_TASK:
                    self._record_rest()
                if math.dist(actual, self.arm_position) > self.limits.initial_displacement_limit_m:
                    self.diagnostics.fail("tracking_error_limit", "authorized origin drift exceeds initial_displacement_limit_m",
                                          category="authorization_drift")
                    self.stop("tracking_error_limit")
                return

            error = self._supervise_active(stream, policy_task)
            if error is None:
                return
        except Exception as exc:
            if self.diagnostics.failure is None:
                self.diagnostics.fail("motion_supervision_failed", exc)
            try:
                self.stop("motion_supervision_failed")
            finally:
                self.log.exception("Franky motion supervision failed")
            return
        start = self.start.ee_position_base_m
        target = self.command.target_ee_position_base_m
        distance = math.dist(start, target)
        progress = sum((p - a) * (t - a) / distance for p, a, t in zip(actual, start, target))
        tolerance = reset_landing_tolerance_m or landing_tolerance_m(distance)
        if error <= tolerance and progress >= distance / 4:
            self.status = "disarmed"
            self._finish("completed", error=error)
            self._summary("completion", "completed")
        else:
            if reset_waypoint is not None:
                self.log.warning("target_not_reached reset_waypoint=%d target_ee_base_m=%s actual_ee_base_m=%s "
                                 "error_m=%.9g landing_tolerance_m=%.9g",
                                 reset_waypoint, target, actual, error, tolerance)
            self.stop("target_not_reached", error=error)

    def _finish(self, status, reason=None, error=None, grip=(None, None)):
        command, self.command = self.command, None
        if command is not None:
            self.publish_result(MotionResult(self.session_id, command.sequence, time.time_ns(), status, reason, error,
                                             *grip))

    def _summary(self, stage, reason, *, snapshot=None, requested=False, confirmed=None):
        if not self.diagnostics.open:
            return
        if snapshot is None:
            snapshot = (time.monotonic_ns(), time.time_ns(), self.raw, self.gripper_sample)
        now, stamp, raw, gripper = snapshot
        self.diagnostics.emit(self.log, now=now, timestamp=stamp, sample=self.sample, raw=raw,
                              commanded=self.commanded_position, gripper=gripper, limits=self.limits,
                              submitted_target=self.submitted_target_ee_base_m,
                              stage=stage, reason=reason, status=self.status,
                              stop_requested=requested, stop_confirmed=confirmed)

    def _interrupt_motion(self, fault, task_finished, *, window=False):
        """Poll before interrupting a stream. Stationarity is checked separately."""
        if self.streaming and self.command is not None and not self.joined and not task_finished:
            try:
                self.poll_motion()
            except Exception:
                self.fault_reason = self.fault_reason or "motion_supervision_failed"
        if self.command is not None and not self.joined:
            self.log_termination("interrupt", level=logging.WARNING, reason=fault or "stop_requested")
            # A finite last target or a hardware fault goes directly to StopMove when interrupted.
            smooth = self.streaming and not self.finishing_task and self.fault_reason is None
            self.joined, sdk_error = stop_motion(
                self.robot, lambda event, **fields: self.log_termination(event, level=logging.WARNING, **fields),
                sdk=self.sdk, smooth=smooth, attempts=1 if self.streaming else 2, fail_on_smooth_timeout=window,
            )
            if not self.joined or sdk_error is not None:
                self.diagnostics.fail("controlled_stop_failed", sdk_error, sdk=sdk_error is not None)
                self.fault_reason = self.fault_reason or "controlled_stop_failed"
                return False
        return None

    def stop(self, fault=None, *, error=None, task_finished=False, window_check=None):
        # A lab-v3 horizon interrupts a live stream, unlike a joined finite target.
        window = window_check is not None
        diag = self.diagnostics
        snapshot = (time.monotonic_ns(), time.time_ns(), self.raw, self.gripper_sample) if diag.open else None
        stage = "finalization" if self.finishing_task or window else self.status
        if fault in ("task_action_rejected", "backend_apply_failed"):
            stage = "submission"
        confirmed = False if fault == "controlled_stop_not_stationary" else None
        if fault and diag.failure is None:
            diag.fail(fault, diag.rejection if fault == "task_action_rejected" else None)
        accepted = self.status == "moving"
        sample = self.sample
        grip = (None, None)
        if self.streaming:
            try:
                grip = self.stop_gripper()
            except Exception as exc:
                diag.fail("robotiq_stop_unconfirmed", exc)
                grip = ("stop_unconfirmed", None)
                self.log.exception("Robotiq task stop failed")
        if self.fault_reason is None:
            self.fault_reason = fault
        if grip[0] == "stop_unconfirmed":
            diag.fail("robotiq_stop_unconfirmed")
            self.fault_reason = self.fault_reason or "robotiq_stop_unconfirmed"
        if diag.open and diag.warnings and self.finishing_task:
            diag.final_joined = self.joined if diag.final_submitted else None
            diag.final_idle = self.final_idle_confirmed
        interrupt_failed = self._interrupt_motion(fault, task_finished, window=window) is False
        if interrupt_failed:
            confirmed = False
        if task_finished:
            error = math.dist(self.sample.ee_position_base_m, self.command.target_ee_position_base_m)
        elif accepted and self.streaming and self.joined and fault != "controlled_stop_not_stationary":
            deadline = time.monotonic() + STOP_WAIT_S
            previous_ms = self.sample.robot_time_ms if self.sample is not None else -1
            try:
                while time.monotonic() < deadline:
                    sample = self.reader.read_state()
                    check_sample_timing(sample, None, self.limits)
                    if window:
                        check_motion_safety(sample, self.raw, self.limits, active=True)
                        commanded, _ = commanded_pose(self.raw)
                        if math.dist(sample.ee_position_base_m, commanded) > self.limits.tracking_error_limit_m:
                            raise RuntimeError("tracking error during final stop")
                        check_motion_envelope(sample, self.start, self.command.target_ee_position_base_m,
                                              self.limits, stream=True)
                    else:
                        check_robot_interlocks(sample, self.raw, self.limits, active=True)
                    if (sample.robot_time_ms > previous_ms and sample.robot_mode == "Idle"
                            and stationary_issue(sample.joint_velocities_rad_s) is None):
                        confirmed = True
                        error = math.dist(sample.ee_position_base_m, self.command.target_ee_position_base_m)
                        break
                    time.sleep(POLL_S)
                else:
                    confirmed = False
                    diag.fail("controlled_stop_not_stationary")
                    self.log_termination("stop_confirmation_timeout", sample=sample, level=logging.WARNING)
                    self.fault_reason = self.fault_reason or "controlled_stop_not_stationary"
            except Exception as exc:
                confirmed = False
                diag.fail("controlled_stop_state_failed", exc)
                self.fault_reason = self.fault_reason or "controlled_stop_state_failed"
                self.log_termination("stop_state_failed", sample=sample, level=logging.ERROR, error=repr(exc))
        horizon = task_finished
        if window:
            # Join may block. Recheck the sender, local stop and fixed-open feedback
            # before reporting completion or allowing another authorization.
            try:
                issue = window_check()
            except Exception as exc:
                issue = "controlled_stop_state_failed"
                diag.fail(issue, exc)
            if confirmed is not True or interrupt_failed:
                confirmed = False
                issue = self.fault_reason or "controlled_stop_failed"
            elif grip[0] != "at_target":
                issue = "robotiq_stop_unconfirmed"
            if issue and issue != "stop_requested":
                diag.fail(issue)
                self.fault_reason = self.fault_reason or issue
            horizon = issue is None and self.fault_reason is None
            diag.window_geometry = diag.geometry(self.sample)
        if confirmed and not interrupt_failed and snapshot and diag.warnings and not task_finished:
            diag.stop_observation(self.sample, sample, snapshot[0])
        if diag.open and diag.warnings and (task_finished or (confirmed and not interrupt_failed)):
            diag.endpoint(sample)
        if accepted and self.streaming:
            self.log_termination("complete" if not self.fault_reason else "failed",
                                 sample=sample,
                                 level=logging.ERROR if self.fault_reason else logging.INFO,
                                 sequence=self.command.sequence,
                                 reason=self.fault_reason or ("task_step_limit" if horizon else "stop_requested"))
        self.finishing_task = False
        self.final_idle_confirmed = False
        self.status = "fault" if self.fault_reason else ("disarmed" if horizon else "stopped")
        if not accepted:
            self.command = None
        elif self.fault_reason:
            self._finish("failed", self.fault_reason, error, grip)
        else:
            self._finish("stopped", "task_step_limit" if horizon else "stop_requested", error, grip)
        self._summary(stage, self.fault_reason or ("task_step_limit" if horizon else "stop_requested"),
                      snapshot=snapshot, requested=not task_finished, confirmed=confirmed)
        if window:
            # The next velocity sample must follow the stop feedback, not the old Move sample.
            self.sample = sample if confirmed else None
            self.measurement = None


def preview_action(controller, adapter, request, measurements, last_sequence):
    result = {"request_id": request.request_id, "session_id": request.session_id,
              "state_sequence": request.state_sequence, "controller_session_id": controller.session_id,
              "raw_action": request.action, "preview_accepted": False, "execution_disabled": True,
              "tcp_validation_status": "unverified", "rejection_reason": None}
    if request.session_id != controller.session_id:
        result["rejection_reason"] = "controller_session_mismatch"
    elif (request.policy_task or PUSH_TASK) != adapter.policy_task:
        result["rejection_reason"] = "policy_task_mismatch"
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
                    reach = adapter.policy_task in REACH_TASKS
                    candidate = adapter.preview(request.action,
                                                measurement=controller.measurement if reach else measurement,
                                                commanded_orientation=(controller.measurement.commanded_ee_quaternion_base_xyzw
                                                                       if reach else None))
                    result.update(candidate.preview_fields())
                    if reach:
                        result.update(policy_task=adapter.policy_task, policy_hz=adapter.control.policy_hz)
                    if candidate.candidate_ee_target_base_m is None:
                        raise ValueError("EE-to-TCP offset is required for action preview")
                    commanded, _ = commanded_pose(controller.raw)
                    actual = controller.measurement.ee_position_base_m
                    target = candidate.candidate_ee_target_base_m
                    if reach and controller.mode != ExecutionMode.XYZ:
                        check_reach_target(actual, commanded, target, controller.limits)
                    else:
                        check_translation(actual, commanded, target, controller.limits, allow_zero=True)
                except ValueError as exc:
                    result["rejection_reason"] = str(exc)
                else:
                    adapter.accept(candidate)
                    result.update(preview_accepted=True, rejection_reason=None)
            break
    return result, last_sequence


def submit_xyz_action(controller, adapter, request, measurements, arm_sequence, interrupted, *,
                      max_increment_m=None, finish_task=False):
    reply = {"request_id": request.request_id, "session_id": request.session_id, "state_sequence": request.state_sequence,
             "xyz_receipt": True, "accepted": False, "gripper_execution_disabled": not request.task,
             "tcp_validation_status": "unverified", "rejection_reason": None, "arm_submitted": False}
    diag = getattr(controller, "diagnostics", None)
    if diag is not None:
        diag.request(request.state_sequence)
    reach = adapter.policy_task in REACH_TASKS
    if reach:
        reply.update(observation_tcp_world_m=None, submission_tcp_world_m=None, commanded_tcp_world_m=None,
                     requested_xyz_m=None, target_tcp_world_m=None)
    if request.session_id != controller.session_id:
        reply["rejection_reason"] = "controller_session_mismatch"
    elif (request.policy_task or PUSH_TASK) != adapter.policy_task:
        reply["rejection_reason"] = "policy_task_mismatch"
    elif not (request.task and controller.status == "moving") and (
            controller.status != "armed" or time.monotonic_ns() >= controller.arm_until_ns):
        reply["rejection_reason"] = "local_xyz_authorization_required"
    elif request.state_sequence <= arm_sequence:
        reply["rejection_reason"] = "xyz_action_must_follow_local_authorization"
    else:
        anchor = next(((stamp, measurement) for sequence, stamp, measurement in reversed(measurements)
                       if sequence == request.state_sequence), None)
        now = time.monotonic_ns()
        if diag is not None and anchor is not None:
            diag.anchor = anchor[0]
        ttl = XYZ_HEARTBEAT_TIMEOUT_NS if request.task else ACTION_PREVIEW_TTL_NS
        if anchor is None or not within_ttl(now, anchor[0], ttl):
            reply["rejection_reason"] = "expired_or_unknown_xyz_state"
            if diag is not None:
                diag.reject(reply["rejection_reason"])
            return reply, None
        try:
            move_xyz = any(request.action[:3])
            if not move_xyz and not request.task:
                raise ValueError("a nonzero XYZ policy action is required")
            measurement = controller.measurement
            if measurement is None:
                raise ValueError("fresh_state_and_velocity_required")
            commanded = commanded_pose(controller.raw)
            if reach:
                # The observation sample authenticates the action. Its TCP is kept for comparison only.
                observation = anchor[1]
                tcp_poses = {
                    "observation_tcp_world_m": (observation.ee_position_base_m, observation.ee_quaternion_base_xyzw),
                    "commanded_tcp_world_m": commanded,
                }
                for field, pose in tcp_poses.items():
                    tcp_base = adapter.tcp_position_base(*pose)
                    if tcp_base is None:
                        raise ValueError("EE-to-TCP offset is required for Reach execution")
                    reply[field] = transform_point(adapter.world_from_base, tcp_base).tolist()
            candidate = adapter.preview(request.action, measurement=measurement,
                                        commanded_orientation=measurement.commanded_ee_quaternion_base_xyzw,
                                        require_seed_in_bounds=not reach, allow_stationary=request.task,
                                        max_increment_m=max_increment_m)
            reply.update(requested_xyz_m=candidate.delta_policy_world_m,
                         target_rate_limited=candidate.target_rate_limited,
                         target_limit_reasons=candidate.target_limit_reasons)
            if reach:
                reply.update(submission_tcp_world_m=transform_point(adapter.world_from_base,
                                                                    candidate.actual_tcp_base_m).tolist(),
                             target_tcp_world_m=candidate.accumulated_target_world_m)
            target = candidate.candidate_ee_target_base_m
            if diag is not None:
                diag.submission_tcp = candidate.actual_tcp_base_m
                if reach:
                    diag.record_reach(candidate, reply, commanded[0], adapter.diagnostic_goal_world_m)
            previous_target = controller.submitted_target_ee_base_m or commanded[0]
            if reach:
                # A zero XYZ action still targets the latest measured TCP and can replace a pending target.
                advance = math.dist(target, previous_target) > 1e-12
            else:
                advance = move_xyz and adapter.target_world_m != candidate.accumulated_target_world_m
            if finish_task and controller.status == "moving" and not controller.joined:
                # Finish the last target as a finite motion, even when it equals the pending target.
                advance = True
            command = RobotCommand(controller.session_id, request.state_sequence, anchor[1].timestamp_ns, COMMAND_TTL_NS,
                                   target, candidate.candidate_ee_quaternion_base_xyzw)
        except ValueError as exc:
            reply["rejection_reason"] = str(exc)
        else:
            receipt = controller.submit(encode(command), interrupted, expires_ns=anchor[0] + ttl, advance=advance,
                                        finish_task=finish_task, policy_task=adapter.policy_task)
            actual = measurement.ee_position_base_m
            velocity = measurement.cartesian_velocity_base
            arm_submitted = receipt.accepted and advance
            reply.update(accepted=receipt.accepted, rejection_reason=receipt.reason, command_sequence=command.sequence,
                         target_ee_position_base_m=command.target_ee_position_base_m,
                         target_tcp_world_m=candidate.accumulated_target_world_m, arm_submitted=arm_submitted,
                         submitted_target_delta_base_m=tuple(t - p for t, p in zip(target, previous_target))
                         if arm_submitted else None,
                         **ee_distances(actual, commanded[0], target),
                         actual_ee_speed_m_s=math.hypot(*velocity[:3]) if velocity is not None else None)
            if receipt.accepted:
                if not advance:
                    reply["target_limit_reasons"] += ("target_unchanged" if move_xyz else "zero_xyz_action",)
                if request.task:
                    reply.update(motion_completion=receipt.motion_completion,
                                 tracking_error_m=receipt.tracking_error_m)
                return reply, candidate
        if controller.status == "armed":
            controller.status = "disarmed"  # An eligible submission consumes the local authorization even on refusal.
    if diag is not None and diag.open:
        if diag.rejection is None:
            diag.reject(reply["rejection_reason"])
        if controller.status == "disarmed":
            diag.fail("command_rejected", diag.rejection)
            # Reach task handling calls stop next. Emit once with the final latched state.
            if not (reach and request.task):
                controller._summary("submission", diag.rejection)
    return reply, None


def reset_state(controller, commanded, orientation):
    sample = controller.sample
    with controller.gripper_lock:
        gripper = controller.gripper_sample
    if not gripper_fresh(gripper, time.monotonic_ns()):
        raise RuntimeError("dynamic reset requires fresh Robotiq feedback")
    return ResetState(sample.ee_position_base_m, commanded, sample.ee_quaternion_base_xyzw, orientation,
                      sample.joint_positions_rad, gripper["registers"]["gPO"], sample.host_observed_unix_ns)


def send_reset_preview(channel, address, result):
    try:
        channel.sendto(json.dumps(result, allow_nan=False, separators=(",", ":")).encode("utf-8"), address)
    except OSError as exc:
        if exc.errno == errno.EMSGSIZE:
            with suppress(OSError):
                channel.sendto(b'{"error":"reset route exceeds the local preview message size"}', address)


@contextmanager
def reset_reply_channel():
    private_directory(XYZ_SOCKET.parent)
    with tempfile.TemporaryDirectory(prefix="pr-", dir=XYZ_SOCKET.parent) as directory:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
            channel.bind(str(Path(directory) / "reply"))
            channel.connect(str(XYZ_SOCKET))
            yield channel


def read_reset_reply(channel):
    result = json.loads(channel.recv(1024 * 1024))
    if "error" in result:
        raise ValueError(result["error"])
    return result


def request_live_reset_preview(config):
    digest = hashlib.sha256(config.read_bytes()).hexdigest()
    with reset_reply_channel() as channel:
        channel.settimeout(VALIDATOR_TIMEOUT_S + 1)
        channel.send(f"preview-reset {digest}".encode("ascii"))
        return read_reset_reply(channel)


def interactive_reset():
    with reset_reply_channel() as channel:
        channel.settimeout(VALIDATOR_TIMEOUT_S + 2 * STOP_WAIT_S + 3)
        channel.send(b"preview-reset interactive")
        preview = read_reset_reply(channel)
        token = preview.pop("confirmation_token")
        print(json.dumps(preview, indent=2), flush=True)
        print("Dynamic route certified by the configured validator." if preview["route_validated"] else
              "Fixed route. Confirm it matches the locally reviewed physical route.", flush=True)
        try:
            answer = input("Type reset to authorize this route: ")
        except EOFError:
            answer = ""
        if answer.strip() != "reset":
            print("Reset cancelled. The policy is stopped.")
            return
        channel.settimeout(len(preview["segments"]) * preview["waypoint_timeout_s"]
                           + ROBOTIQ_MOVE_TIMEOUT_S + 2 * STOP_WAIT_S + 3)
        channel.send(f"confirm-reset {time.monotonic_ns()} {token}".encode("ascii"))
        try:
            print(json.dumps(read_reset_reply(channel), indent=2))
        except (KeyboardInterrupt, OSError):
            with suppress(OSError):
                channel.send(b"stop")
            raise


def read_reset_state(controller, interrupted, publish_state):
    time.sleep(POLL_S)
    if interrupted():
        raise RuntimeError("episode reset interrupted")
    controller.read()
    publish_state(controller.state())
    if controller.sample is None or controller.fault_reason is not None:
        raise RuntimeError(controller.fault_reason or "no fresh robot measurement during reset")


def settled_reset_pose(controller, plan):
    sample = controller.sample
    check_motion_safety(sample, controller.raw, controller.limits, active=True)
    commanded, orientation = planner_start(controller.raw, sample, require_rest=False)
    if orientation_error(orientation, plan.orientation) > RESET_ORIENTATION_TOLERANCE_RAD:
        raise RuntimeError("commanded EE orientation differs from the approved reset orientation")
    if (controller.measurement.cartesian_velocity_base is None or sample.robot_mode != "Idle"
            or stationary_issue(sample.joint_velocities_rad_s) is not None
            or not planner_at_rest(controller.raw, sample)):
        return None
    return commanded, orientation


def wait_for_reset_settling(controller, plan, read, deadline_ns, ready):
    settled = False
    while time.monotonic_ns() < deadline_ns:
        read()
        pose = settled_reset_pose(controller, plan)
        if ready() and pose is not None:
            if settled and time.monotonic_ns() < deadline_ns:
                return pose
            settled = True
        else:
            settled = False
    raise RuntimeError("episode reset settling exceeded the motion deadline")


def execute_episode_reset(controller, plan, interrupted, publish_state, gripper_idle, restore_gripper, prepared=None):
    """Run each return waypoint with the existing one-shot supervision."""
    def read_stopped():
        read_reset_state(controller, interrupted, publish_state)

    def stationary():
        read_stopped()
        pose = settled_reset_pose(controller, plan)
        if pose is None:
            raise RuntimeError("robot moved during reset validation or gripper restore")
        return pose

    task_limits = controller.limits
    try:
        controller.limits = plan.limits_for_reset(task_limits)
        controller.resetting = True
        controller.sample = None  # Start a new velocity estimate after stopping the policy.
        deadline = time.monotonic_ns() + int(STOP_WAIT_S * 1e9)
        commanded, orientation = wait_for_reset_settling(controller, plan, read_stopped, deadline, gripper_idle)
        dynamic = plan.dynamic is not None
        targets = plan.targets
        home = targets[-1]
        home_tolerance = plan.landing_tolerance_m or landing_tolerance_m(0.0)
        if dynamic:
            start = reset_state(controller, commanded, orientation)

            def monitor_validation():
                stationary()
                if not gripper_idle():
                    raise RuntimeError("Robotiq became active during reset validation")

            if prepared is None:
                targets, _, windows, motion_windows = plan.prepare_dynamic(start, controller.limits, monitor_validation)
                commanded, orientation = stationary()
            else:
                start, (targets, _, windows, motion_windows) = prepared
            plan.dynamic.check_start(reset_state(controller, commanded, orientation))
        else:
            plan.validate(controller.sample.ee_position_base_m, commanded, orientation, controller.limits)

        def verify_window(window, commanded, orientation, *, check_gripper=True):
            state = reset_state(controller, commanded, orientation)
            window.check(state)
            if check_gripper and state.gripper_position != start.gripper_position:
                raise RuntimeError("Robotiq position changed during the validated return")

        # The local reset grant owns the controller until all segments have settled.
        controller.status = "disarmed"
        for index, target in enumerate(targets):
            actual = controller.sample.ee_position_base_m
            distance = math.dist(actual, target)
            tolerance = plan.landing_tolerance_m or landing_tolerance_m(distance)
            if index == len(targets) - 1:
                home_tolerance = tolerance
            if not gripper_idle():
                raise RuntimeError("Robotiq became active during reset")
            if dynamic:
                verify_window(windows[index], commanded, orientation)
                verify_window(motion_windows[index], commanded, orientation)
            if max(distance, math.dist(commanded, target)) < MIN_OBSERVED_M:
                check_translation(actual, commanded, target, controller.limits, allow_zero=True)
                continue
            issue = controller.arm()
            if issue is not None:
                raise RuntimeError(issue)
            command = RobotCommand(controller.session_id, controller.sequence, time.time_ns(), COMMAND_TTL_NS,
                                   target, plan.orientation)
            receipt = controller.submit(encode(command), interrupted)
            if not receipt.accepted:
                raise RuntimeError(receipt.reason)

            def check_pending_waypoint():
                if not gripper_idle():
                    raise RuntimeError("Robotiq became active during reset waypoint")
                if dynamic:
                    verify_window(motion_windows[index], *commanded_pose(controller.raw))
                return True

            while controller.status == "moving":
                read_stopped()
                check_pending_waypoint()
                controller.supervise(reset_waypoint=index + 1, reset_landing_tolerance_m=tolerance)
            if controller.status != "disarmed":
                raise RuntimeError(controller.fault_reason or "reset waypoint did not complete")
            commanded, orientation = wait_for_reset_settling(
                controller, plan, read_stopped, controller.deadline_ns, check_pending_waypoint,
            )

        def monitor_gripper_restore(submitted):
            commanded, orientation = stationary()
            if dynamic:
                verify_window(windows[-1], commanded, orientation, check_gripper=not submitted)
            # Fresh feedback must remain within the same accepted home region.
            if math.dist(controller.sample.ee_position_base_m, home) > home_tolerance:
                raise RuntimeError("EE drifted from the reset endpoint")

        return restore_gripper(monitor_gripper_restore)
    except BaseException:
        if controller.status in ("armed", "moving"):
            controller.stop(None if interrupted() else "episode_reset_failed")
        if controller.status != "fault":
            controller.status = "stopped"
        raise
    finally:
        controller.limits = task_limits
        controller.resetting = False


def prepare_reset_preview(controller, reset_plan, interactive, read, reset_gripper_idle):
    task_limits = controller.limits
    try:
        controller.limits = reset_plan.limits_for_reset(task_limits)
        return _preview_route(controller, reset_plan, interactive, read, reset_gripper_idle)
    finally:
        controller.limits = task_limits


def _preview_route(controller, reset_plan, interactive, read, reset_gripper_idle):
    if interactive:
        deadline = time.monotonic_ns() + int(STOP_WAIT_S * 1e9)
        commanded, orientation = wait_for_reset_settling(controller, reset_plan, read, deadline, reset_gripper_idle)
    else:
        issue = controller._admission_issue()
        if issue is None:
            issue = stationary_issue(controller.sample.joint_velocities_rad_s)
        if issue is not None:
            raise ValueError(issue)
        commanded, orientation = planner_start(controller.raw, controller.sample)
    if reset_plan.dynamic is None:
        result = reset_plan.preview(controller.sample.ee_position_base_m, commanded, orientation, controller.limits)
        if interactive:
            result.update(mode="fixed", route_validated=False)
        return result, None
    if not reset_gripper_idle():
        raise ValueError("dynamic reset preview requires a stationary Robotiq")
    snapshot = reset_state(controller, commanded, orientation)

    def monitor():
        read()
        if settled_reset_pose(controller, reset_plan) is None or not reset_gripper_idle():
            raise RuntimeError("robot moved during reset preview")

    route = reset_plan.prepare_dynamic(snapshot, controller.limits, monitor)
    _, segments, _, _ = route
    result = reset_plan.preview_segments(segments, reset_plan.orientation)
    result.update(mode="dynamic", start=asdict(snapshot), route_validated=True)
    return result, (snapshot, route)


def grip_outcome(sample, grip_sent, grip_sent_ns):
    if not gripper_fresh(sample, time.monotonic_ns()):
        return None, None
    registers = sample["registers"]
    actual = registers["gPO"]
    if (sample["host_observed_monotonic_ns"] < grip_sent_ns or registers["gGTO"] != 1
            or registers["gPR"] != grip_sent):
        return None, actual
    if registers["gOBJ"] == 2 and actual <= grip_sent:
        return "closing_contact", actual
    if registers["gOBJ"] == 3 and abs(actual - grip_sent) <= ROBOTIQ_POSITION_TOLERANCE:
        return "at_target", actual
    return ("opening_contact" if registers["gOBJ"] == 1 else None), actual


def validate_interfaces(state_only, preview_adapter, execute_xyz, execute_task, robotiq_message_type,
                        robotiq_output_type, reset_plan, reset_output_type, policy_hz):
    if preview_adapter is not None and not state_only:
        raise ValueError("action preview requires state-only mode")
    if execute_xyz and (not state_only or preview_adapter is None):
        raise ValueError("XYZ execution requires the network preview interface")
    if execute_task and (not execute_xyz or robotiq_message_type is None):
        raise ValueError("SAC task mode requires Robotiq input and output")
    if reset_plan is not None and (not execute_xyz or robotiq_message_type is None
                                   or (robotiq_output_type or reset_output_type) is None):
        raise ValueError("episode reset requires a Policy execution mode and Robotiq input and output")
    if not 4 <= policy_hz <= 20:
        raise ValueError("policy_hz must be between 4 and 20")
    return execution_mode(state_only, preview_adapter is not None, execute_xyz, execute_task)


def run_controller(ros, string_type, trigger_type, trigger_response, sdk, robot, limits, *,
                   state_only=True, robotiq_message_type=None, preview_adapter=None, execute_xyz=False,
                   robotiq_output_type=None, policy_hz=TASK_HZ, reset_plan=None, reset_output_type=None):
    check_names(ros)
    execute_task = robotiq_output_type is not None
    mode = validate_interfaces(state_only, preview_adapter, execute_xyz, execute_task, robotiq_message_type,
                               robotiq_output_type, reset_plan, reset_output_type, policy_hz)
    print(json.dumps(configuration_summary(limits, mode.value), allow_nan=False), file=sys.stderr, flush=True)
    task_period_ns = round(1e9 / policy_hz)
    policy_task = preview_adapter.policy_task if execute_task else None
    windowed = policy_task == LAB_REACH_TASK
    if windowed and task_period_ns != preview_adapter.control.period_ns:
        raise ValueError("lab-v3 Reach requires 8 Hz")
    grant_after_ns = 0
    max_increment_m = limits.push_increment_m(task_period_ns) if policy_task == PUSH_TASK else None
    pending = deque(maxlen=1)
    arm, stop, shutdown = threading.Event(), threading.Event(), threading.Event()
    reset_requested = threading.Event() if reset_plan is not None else None
    reset_digest = reset_plan.config_sha256.encode("ascii") if reset_plan is not None else None
    reset_previews = deque(maxlen=1)
    prepared_reset = confirmed_reset = None
    last_reset_request_ns = 0
    resources = []
    controller = None
    xyz_channel = xyz_candidate = xyz_request = None
    final_delay = task_period_ns if windowed else max(task_period_ns, GRIPPER_PERIOD_NS) + int(POLL_S * 1e9)
    progress = TaskProgress(task_period_ns, final_delay)
    arm_sequence = 0
    task_settings = grip_pending = grip_sent = None
    grip_sent_ns = 0

    def interrupted():
        return stop.is_set() or shutdown.is_set() or ros.is_shutdown()

    def request_reset(stamp):
        nonlocal last_reset_request_ns
        if stamp > last_reset_request_ns:
            last_reset_request_ns = stamp
            reset_requested.set()

    reset_callback = request_reset if reset_plan is not None else None

    def queue_reset_preview(address, digest):
        if reset_plan is None:
            send_reset_preview(xyz_channel, address, {"error": "controller has no reset configuration loaded"})
            return
        if digest == b"interactive":
            stop.set()
        reset_previews.append((address, digest))

    def confirm_reset(address, stamp, token):
        nonlocal prepared_reset, confirmed_reset
        if (prepared_reset is None or prepared_reset[:2] != (address, token)
                or controller.status != "stopped" or controller.fault_reason is not None or interrupted()
                or reset_requested.is_set() or stamp <= last_reset_request_ns):
            send_reset_preview(xyz_channel, address, {"error": "reset preview is no longer available"})
            return
        confirmed_reset = (address, prepared_reset[2])
        prepared_reset = None
        request_reset(stamp)

    def xyz_interrupted():
        poll_xyz_access(xyz_channel, None, stop, reset=reset_callback, reset_digest=reset_digest)
        return interrupted() or preview_sub.get_num_connections() != 1

    def handle_action(task_active, now):
        nonlocal last_preview_sequence, xyz_candidate, xyz_request, grip_pending
        try:
            request = decode(pending.popleft())
            if not isinstance(request, ActionPreview):
                raise ValueError("expected an action_preview message")
        except (ValueError, RecursionError, OverflowError) as exc:
            if policy_task in REACH_TASKS and controller.diagnostics.open:
                controller.diagnostics.action_events["invalid_action"] += 1
                controller.diagnostics.event("ERROR", "invalid_action")
            ros.logwarn(f"Panda preview: {exc}")
            return None
        if not request.execute_xyz:
            reply, last_preview_sequence = preview_action(
                controller, preview_adapter, request, recent, last_preview_sequence,
            )
            return reply
        if execute_xyz and not execute_task and request == xyz_request:
            progress.last_message_ns = time.monotonic_ns()
            return None
        if execute_task and request.task:
            if not task_active or not progress.remaining:
                return None
            skipped = request.state_sequence <= controller.last_command_sequence
            if policy_task in REACH_TASKS:
                controller.diagnostics.skipped(now, skipped)
            if skipped:
                return None
        if not execute_xyz or request.task != execute_task:
            return None

        reply, candidate = submit_xyz_action(
            controller, xyz_adapter, request, recent, arm_sequence, xyz_interrupted,
            max_increment_m=max_increment_m, finish_task=execute_task and not windowed and progress.remaining == 1,
        )
        if candidate is None:
            if execute_task and reply["rejection_reason"] != "expired_or_unknown_xyz_state":
                # Only a consumed first authorization with no SDK attempt can end
                # via the rejection receipt alone. Never infer this from a timeout.
                no_motion = (windowed and controller.status == "disarmed"
                             and controller.command is None and grip_sent is None
                             and controller.diagnostics.open and controller.diagnostics.accepted == 0
                             and controller.diagnostics.submissions == 0)
                controller.stop("task_action_rejected")
                if no_motion and controller.fault_reason == "task_action_rejected":
                    reply.update(rejected_before_motion=True, final_controller_state=controller.status,
                                 failed_check=controller.diagnostics.failed_check)
                if xyz_adapter.policy_task in REACH_TASKS:
                    controller.log.warning("Reach action refused: %s", json.dumps(reply, allow_nan=False))
        elif execute_task:
            submitted_ns = time.monotonic_ns()
            interval, arm_interval = progress.accept(submitted_ns, reply["arm_submitted"])
            if windowed and not progress.remaining:
                controller.diagnostics.window_due_ns = progress.next_ns
            xyz_adapter.accept(candidate)
            grip_pending = candidate.candidate_robotiq_rpr
            reply.update(task_steps_remaining=progress.remaining,
                         target_robotiq_rpr=grip_pending, policy_hz=policy_hz,
                         action_update_hz=1e9 / interval if interval else None,
                         arm_submission_hz=1e9 / arm_interval if arm_interval else None)
        else:
            xyz_candidate = candidate
            xyz_request, progress.last_message_ns = request, time.monotonic_ns()
        return reply

    def grip_health(now):
        return (gripper_fresh(controller.gripper_sample, now)
                and gripper_pub.get_num_connections() == gripper_sub.get_num_connections() == 1)

    def window_check():
        poll_xyz_access(xyz_channel, None, stop, reset=reset_callback, reset_digest=reset_digest)
        if preview_sub.get_num_connections() != 1:
            return "xyz_action_sender_disconnected"
        if not grip_health(time.monotonic_ns()) or grip_outcome(controller.gripper_sample, 0, grip_sent_ns)[0] != "at_target":
            return "robotiq_stop_unconfirmed"
        return "stop_requested" if interrupted() else None

    def stop_gripper():
        nonlocal grip_pending, grip_sent
        grip_pending = None
        if grip_sent is None:
            return None, None
        position, sample = grip_sent, controller.gripper_sample
        status, actual = grip_outcome(sample, grip_sent, grip_sent_ns)
        grip_sent = None
        if status in ("at_target", "closing_contact"):
            return status, actual
        if (gripper_pub.get_num_connections() == 1 and isinstance(sample, dict)
                and sample["registers"]["gACT"] == 1):
            try:
                stop_robotiq(gripper_pub, robotiq_output_type, position, *task_settings)
                return "stop_requested", actual
            except Exception:
                controller.log.exception("Robotiq task stop submission failed")
        return "stop_unconfirmed", actual

    def reset_interrupted():
        poll_xyz_access(xyz_channel, None, stop)
        return interrupted()

    def publish_reset_state(state):
        state_pub.publish(encode(replace(state, controller_status="stopped")))

    def reset_gripper_idle():
        sample = controller.gripper_sample
        if (not gripper_fresh(sample, time.monotonic_ns())
                or gripper_pub.get_num_connections() != 1 or gripper_sub.get_num_connections() != 1):
            raise RuntimeError("reset requires fresh Robotiq feedback and one driver")
        registers = sample["registers"]
        return (registers["gGTO"], registers["gOBJ"]) != (1, 0)

    def preview_reset(address, digest):
        nonlocal prepared_reset
        interactive = digest == b"interactive"

        def read():
            publish = publish_reset_state if interactive else lambda state: state_pub.publish(encode(state))
            read_reset_state(controller, reset_interrupted, publish)

        try:
            if not interactive and digest != reset_digest:
                raise ValueError("reset preview configuration digest mismatch")
            if (controller.status not in ("disarmed", "stopped") or controller.fault_reason is not None
                    or arm.is_set() or task_settings is not None or interrupted()):
                raise ValueError("reset preview requires an idle controller with no active policy authorization")
            result, prepared = prepare_reset_preview(
                controller, reset_plan, interactive, read, reset_gripper_idle,
            )
            if interactive:
                token = uuid.uuid4().hex
                prepared_reset = (address, token.encode("ascii"), prepared)
                result.update(confirmation_token=token, waypoint_timeout_s=limits.timeout)
        except (ValueError, RuntimeError) as exc:
            result = {"error": str(exc)}
        send_reset_preview(xyz_channel, address, result)

    def restore_reset_gripper(monitor):
        submitted = False

        def mark_submitted():
            nonlocal submitted
            if reset_interrupted():
                raise RuntimeError("Robotiq reset submission interrupted")
            submitted = True

        output_type = robotiq_output_type or reset_output_type
        try:
            return gripper_move(ros, gripper_sub, gripper_pub, lambda: controller.gripper_sample,
                                output_type, *reset_plan.gripper, monitor=lambda: monitor(submitted),
                                on_submit=mark_submitted)
        except BaseException:
            if submitted:
                try:
                    check_gripper_owner(ros)
                    if gripper_pub.get_num_connections() != 1:
                        raise RuntimeError("Robotiq stop connection unavailable")
                    stop_robotiq(gripper_pub, output_type, *reset_plan.gripper)
                except Exception:
                    controller.log.exception("Robotiq reset stop could not be submitted")
                controller.stop("reset_gripper_unconfirmed")
            raise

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

        controller = Controller(sdk, robot, limits, publish_result, mode=mode,
                                stop_gripper=stop_gripper if execute_task else None)

        if policy_task in REACH_TASKS:
            diag = controller.diagnostics
            diag.period_ns = task_period_ns
            diag.geometry_adapter = preview_adapter
            try:
                diag.events = EventLog(controller.log)
                resources.append(diag.events.close)
                diag.event("INFO", "controller_started", controller_session_id=controller.session_id)
            except Exception:
                diag.events = None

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
        if execute_task or reset_plan is not None:
            check_gripper_topics(ros)
            gripper_pub = ros.Publisher(ROBOTIQ_OUTPUT, robotiq_output_type or reset_output_type, queue_size=1)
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
                grant = poll_xyz_access(xyz_channel, controller.status == "disarmed" and task_settings is None, stop,
                                        grant_after_ns=grant_after_ns, reset=reset_callback, reset_digest=reset_digest,
                                        preview_reset=queue_reset_preview, confirm_reset=confirm_reset)
                if grant is not None and bool(grant) == execute_task:
                    arm.set()
            if stop.is_set():
                controller.stop()
                arm.clear()
                task_settings = None
                prepared_reset = None
                if confirmed_reset is not None:
                    send_reset_preview(xyz_channel, confirmed_reset[0], {"error": "episode reset interrupted"})
                    confirmed_reset = None
                if reset_requested is not None:
                    reset_requested.clear()
                stop.clear()
            if reset_requested is not None and reset_requested.is_set():
                reset_requested.clear()
                address, prepared = confirmed_reset or (None, None)
                confirmed_reset = prepared_reset = None
                arm.clear()
                pending.clear()
                if controller.fault_reason is not None:
                    ros.logwarn(f"Panda episode reset refused: {controller.fault_reason}")
                    if address:
                        send_reset_preview(xyz_channel, address, {"error": controller.fault_reason})
                    continue
                publish_reset_state(controller.state())
                controller.stop()  # Finish the active policy under its original session.
                task_settings = grip_pending = grip_sent = xyz_request = xyz_candidate = None
                progress.remaining = progress.next_ns = 0
                recent.clear()
                preview_adapter.reset()
                xyz_adapter.reset()
                if controller.fault_reason is None:
                    controller.session_id = uuid.uuid4().hex
                    controller.last_command_sequence = controller.last_command_timestamp = 0
                    state_pub.publish(encode(controller.state()))
                    try:
                        check_gripper_owner(ros)
                        outcome, position = execute_episode_reset(
                            controller, reset_plan, reset_interrupted, publish_reset_state,
                            reset_gripper_idle, restore_reset_gripper, prepared,
                        )
                        controller.log.info("Episode reset complete, Robotiq %s at gPO=%d", outcome, position)
                        reply = {"status": controller.status, "robotiq_status": outcome, "gripper_gpo": position}
                    except (ValueError, RuntimeError) as exc:
                        ros.logwarn(f"Panda episode reset failed: {exc}")
                        reply = {"error": str(exc)}
                    finally:
                        pending.clear()
                        poll_xyz_access(xyz_channel, None, stop)
                        state_pub.publish(encode(controller.state()))
                else:
                    ros.logwarn(f"Panda episode reset refused: {controller.fault_reason}")
                    reply = {"error": controller.fault_reason}
                if address:
                    send_reset_preview(xyz_channel, address, reply)
                continue
            controller.read()
            if reset_previews:
                preview_reset(*reset_previews.popleft())
            if execute_xyz and controller.status == "moving" and (
                    (disconnected := preview_sub.get_num_connections() != 1)
                    or (not controller.finishing_task
                        and time.monotonic_ns() - progress.last_message_ns >= XYZ_HEARTBEAT_TIMEOUT_NS)):
                controller.diagnostics.fail("xyz_action_sender_disconnected",
                                            "sender connection count != 1" if disconnected else "accepted action timeout")
                controller.stop("xyz_action_sender_disconnected")
            now = time.monotonic_ns()
            if task_settings is not None and controller.status in ("armed", "moving"):
                if not grip_health(now):
                    controller.stop("robotiq_feedback_unavailable")
                elif grip_sent is not None and grip_outcome(controller.gripper_sample, grip_sent, grip_sent_ns)[0] == "opening_contact":
                    controller.stop("robotiq_opening_contact")
            if (not state_only or execute_xyz) and not interrupted():
                controller.supervise(policy_task=policy_task)
                if arm.is_set():
                    arm.clear()
                    if execute_task and task_settings is None:
                        try:
                            check_gripper_owner(ros)
                            sample = controller.gripper_sample
                            if (not grip_health(time.monotonic_ns())
                                    or (sample["registers"]["gGTO"] == 1 and sample["registers"]["gOBJ"] == 0)):
                                raise RuntimeError("task requires one ready, stationary Robotiq driver")
                        except Exception as exc:
                            ros.logwarn(f"Panda task refused: {exc}")
                            continue
                        if xyz_interrupted():
                            continue
                        steps, *task_settings = grant
                        pending.clear()
                        progress.authorize(steps)
                        grip_sent_ns = 0
                        xyz_request = None
                        xyz_adapter.reset()
                    issue = controller.arm(policy=preview_adapter.policy_task if execute_xyz else None,
                                           steps=progress.remaining if execute_task else None)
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
                elif task_settings is not None and controller.status == "moving":
                    if windowed and progress.completion_due(now):
                        controller.stop(window_check=window_check)
                        grant_after_ns = time.monotonic_ns()
                        pending.clear()
                        recent.clear()
                        xyz_adapter.reset()
                        task_settings = grip_pending = grip_sent = None
                        progress = TaskProgress(task_period_ns, final_delay)
                        # Publish a new measurement on the next tick, never the pre-stop Move sample.
                        shutdown.wait(POLL_S)
                        continue
                    elif progress.completion_due(now) and controller.final_idle_confirmed:
                        controller.stop(task_finished=True)
                    elif grip_pending is not None and now - grip_sent_ns >= GRIPPER_PERIOD_NS and not xyz_interrupted():
                        if grip_pending != grip_sent:
                            try:
                                position = grip_pending
                                output = robotiq_output_type(rACT=1, rGTO=1, rATR=0, rPR=position,
                                                             rSP=task_settings[0], rFR=task_settings[1])
                                grip_sent, grip_sent_ns = position, time.monotonic_ns()
                                gripper_pub.publish(output)
                            except Exception:
                                controller.log.exception("Robotiq task target submission failed")
                                controller.stop("robotiq_step_failed")
                        grip_pending = None
            if task_settings is not None and controller.status not in ("armed", "moving"):
                task_settings = None
            state = controller.state()
            if preview_adapter is not None:
                task_active = task_settings is not None
                if state.valid and (state.measurement.robot_mode == "Idle" or
                                    (task_active and state.measurement.robot_mode == "Move")):
                    recent.append((state.sequence, controller.sample.host_observed_monotonic_ns, state.measurement))
                else:
                    recent.clear()
                    preview_adapter.reset()
                    if execute_xyz and controller.status == "disarmed":
                        xyz_adapter.reset()
                if (pending and not interrupted() and (not task_active or now >= progress.next_ns)
                        and not (windowed and controller.status == "armed"
                                 and controller.waiting_for_rest(time.monotonic_ns()))):
                    reply = handle_action(task_active, now)
                    if reply is not None:
                        if reply.get("rejected_before_motion"):
                            state = replace(state, controller_status=controller.status, fault_reason=controller.fault_reason)
                        preview_pub.publish(json.dumps(reply, allow_nan=False))
            state_pub.publish(encode(state))
            wait_s = POLL_S
            if windowed and task_settings is not None:
                wait_s = progress.window_wait_ns(time.monotonic_ns(), round(POLL_S * 1e9)) / 1e9
            elif task_settings is not None:
                remaining_s = (progress.next_ns - time.monotonic_ns()) / 1e9
                if remaining_s > 0:
                    wait_s = max(POLL_S / 2, min(wait_s, remaining_s))
            shutdown.wait(wait_s)
    finally:
        try:
            if controller is not None:
                controller.stop()
        finally:
            shutdown.set()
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


def stop_robotiq(pub, output_type, position, speed, force):
    pub.publish(output_type(rACT=1, rGTO=0, rATR=0, rPR=position, rSP=speed, rFR=force))


def gripper_move(ros, sub, pub, feedback, output_type, position, speed, force, *, monitor=None, on_submit=None):
    """Submit and confirm one gripper position request."""
    command = output_type(rACT=1, rGTO=1, rATR=0, rPR=position, rSP=speed, rFR=force)
    deadline = time.monotonic() + SEND_WAIT_S
    submitted_ns = None
    checked_publishers = acknowledged = False
    while time.monotonic() < deadline and not ros.is_shutdown():
        if monitor is not None:
            monitor()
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
                check_gripper_owner(ros)
                checked_publishers = True
                continue  # Recheck feedback freshness after the Master call.
            if registers["gPR"] == position and at_target:
                return "already_at_target", actual
            if ros.is_shutdown() or gripper_problem(feedback()) is not None:
                raise RuntimeError("Robotiq submission interrupted")
            submitted_ns = now
            if on_submit is not None:
                on_submit()
            pub.publish(command)
            deadline = time.monotonic() + ROBOTIQ_MOVE_TIMEOUT_S
        elif sample["host_observed_monotonic_ns"] > submitted_ns:
            if echo:
                acknowledged = True
                if at_target:
                    return "completed", actual
                if registers["gOBJ"] in (1, 2):
                    raise RuntimeError(f"Robotiq reported contact at gPO={actual}; target unconfirmed")
            elif acknowledged:
                raise RuntimeError("Robotiq stopped echoing the submitted position")
        time.sleep(POLL_S)
    if submitted_ns is not None:
        raise RuntimeError(f"Robotiq target unconfirmed after submission (last gPO={actual})")
    raise RuntimeError("no fresh Robotiq feedback and unique command connection before timeout")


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
        return gripper_move(ros, sub, pub, lambda: latest, output_type, position, speed, force)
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
    serve.add_argument("--limits", type=lambda value: Path(value) if value else None)
    serve.add_argument("--confirm-fci-and-collision-settings", action="store_true", required=True)
    serve.add_argument("--ros-mode", choices=("local", "state-only", "action-xyz", "action-task"), default="state-only")
    serve.add_argument("--robotiq-feedback", choices=("true", "false"), default="false")
    serve.add_argument("--action-preview-config", help="use the existing ROS Policy YAML for action targets")
    serve.add_argument("--policy-hz", type=float, default=TASK_HZ, help="continuous task decision limit (4–20 Hz)")
    serve.add_argument("--reset-config", help="opt in to a locally authorized episode reset route JSON")
    access = modes.add_parser("xyz-access", help="authorize or stop Policy execution locally")
    operation = access.add_mutually_exclusive_group(required=True)
    operation.add_argument("--authorize-xyz", action="store_true", help="confirm site approval for this XYZ trial")
    operation.add_argument("--authorize-motion-test", type=int, choices=(2, 8, 64, 200),
                           help=f"authorize one motion test with Robotiq rSP={MOTION_TEST_RSP}, rFR={MOTION_TEST_RFR}")
    operation.add_argument("--authorize-task", type=int, nargs=3, metavar=("STEPS", "SPEED", "FORCE"),
                           help="authorize one bounded 4D task with approved Robotiq byte settings")
    operation.add_argument("--stop", action="store_true", help="request a stop and revoke the authorization")
    reset = modes.add_parser("reset", help="preview or locally authorize one episode reset")
    reset_mode = reset.add_mutually_exclusive_group(required=True)
    reset_mode.add_argument("--interactive", action="store_true", help="stop, preview, and confirm the loaded reset route")
    reset_mode.add_argument("--dry-run", action="store_true", help="preview a route without authorizing motion")
    reset_mode.add_argument("--authorize", action="store_true", help="authorize one reset using the loaded local route")
    reset.add_argument("--config", type=Path, help="the reset JSON loaded by the controller")
    reset.add_argument("--limits", type=Path, help="the controller's approved hardware limits JSON")
    reset.add_argument("--start-ee-base-m", type=float, nargs=3, metavar="M", help="measured start pose for dry run")
    reset.add_argument("--commanded-ee-base-m", type=float, nargs=3, metavar="M", help="commanded start pose for dry run")
    reset.add_argument("--ee-quaternion-base-xyzw", type=float, nargs=4, metavar="Q", help="commanded orientation for dry run")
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
        if args.mode == "reset":
            if args.interactive:
                if any(value is not None for value in (args.config, args.limits, args.start_ee_base_m,
                                                        args.commanded_ee_base_m, args.ee_quaternion_base_xyzw)):
                    parser.error("interactive reset uses the controller's state, loaded route, and loaded limits")
                interactive_reset()
                return 0
            if args.config is None:
                parser.error("--config is required for reset --dry-run or --authorize")
            if args.dry_run:
                if args.start_ee_base_m is None:
                    if any(value is not None for value in (args.limits, args.commanded_ee_base_m, args.ee_quaternion_base_xyzw)):
                        parser.error("live reset preview uses the controller's state and loaded limits")
                    result = request_live_reset_preview(args.config)
                else:
                    if args.limits is None:
                        parser.error("manual reset preview requires --limits")
                    limits = Limits.load(args.limits)
                    plan = ResetPlan.load(args.config, limits)
                    start = finite_vector(args.start_ee_base_m, 3, "measured start")
                    commanded = finite_vector(args.commanded_ee_base_m or start, 3, "commanded start")
                    orientation = unit_quaternion(args.ee_quaternion_base_xyzw or plan.orientation, "commanded start quaternion")
                    result = plan.preview(start, commanded, orientation, limits)
                print(json.dumps(result, indent=2))
            else:
                if any(value is not None for value in (args.limits, args.start_ee_base_m, args.commanded_ee_base_m,
                                                        args.ee_quaternion_base_xyzw)):
                    parser.error("reset --authorize uses the live controller state and its loaded limits")
                private_directory(XYZ_SOCKET.parent)
                digest = hashlib.sha256(args.config.read_bytes()).hexdigest()
                data = f"reset {time.monotonic_ns()} {digest}".encode("ascii")
                with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
                    channel.settimeout(1.0)
                    channel.sendto(data, str(XYZ_SOCKET))
                print("Local reset requested. Check the controller log and wait for disarmed state.")
            return 0
        if args.mode == "xyz-access":
            private_directory(XYZ_SOCKET.parent)
            task = args.authorize_task or []
            if args.authorize_motion_test is not None:
                task = [args.authorize_motion_test, MOTION_TEST_RSP, MOTION_TEST_RFR]
                print(f"运动测试授权 {task[0]} 步，Robotiq rSP={task[1]}，rFR={task[2]}", flush=True)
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
        if args.mode == "serve" and not 4 <= args.policy_hz <= 20:
            parser.error("--policy-hz must be between 4 and 20")
        execute_xyz = execute_task or (args.mode == "serve" and args.ros_mode == "action-xyz")
        preview_adapter = None
        reset_plan = None
        limits = None
        if args.mode == "serve":
            if args.reset_config and not execute_xyz:
                raise ValueError("reset configuration requires action-xyz or action-task ROS mode")
            if args.action_preview_config:
                if not networked:
                    raise ValueError("action preview requires a network ROS mode")
                preview_adapter = load_preview_adapter(Path(args.action_preview_config))
            elif execute_task and args.limits is None:
                from panda_deployment.action_adapter import ActionAdapter
                preview_adapter = ActionAdapter.lab_reach()
            if execute_task and preview_adapter is not None and preview_adapter.policy_task == LAB_REACH_TASK:
                if args.limits or args.reset_config:
                    raise ValueError("lab-v3 action-task uses fixed limits and independent reset")
                limits = Limits.lab_reach()
            elif args.limits is None:
                parser.error("--limits is required outside lab-v3 action-task")
            if (preview_adapter is not None and preview_adapter.policy_task in REACH_TASKS
                    and args.policy_hz != preview_adapter.control.policy_hz):
                raise ValueError(f"Reach requires --policy-hz {preview_adapter.control.policy_hz}")
            if execute_xyz and preview_adapter is None:
                raise ValueError("Policy execution requires the existing Policy YAML")
            reach = execute_xyz and preview_adapter.policy_task in REACH_TASKS
            reach_only = (preview_adapter is not None and preview_adapter.policy_task in REACH_TASKS
                          and (execute_task or not execute_xyz) and not args.reset_config)
            if limits is None and (reach or reach_only or args.reset_config):
                limits = Limits.load(args.limits, require_approved_dynamics=reach, reach_only=reach_only)
            if reach and preview_adapter.policy_task == LAB_REACH_TASK:
                if not execute_task:
                    raise ValueError("lab-v3 execution requires action-task with gripper feedback")
                validate_lab_start(limits)
            if args.reset_config:
                reset_plan = ResetPlan.load(Path(args.reset_config), limits)
        robotiq_message_type = robotiq_output_type = None
        serve_feedback = (execute_task or reset_plan is not None
                          or (args.mode == "serve" and args.robotiq_feedback == "true"))
        if manual_gripper or serve_feedback:
            if serve_feedback and not networked:
                raise ValueError("Robotiq feedback requires a network ROS mode")
            try:
                from robotiq_2f_gripper_control.msg import Robotiq2FGripper_robot_input as robotiq_message_type
                if manual_gripper or execute_task or reset_plan is not None:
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
            if limits is None:
                limits = Limits.load(args.limits)
            address = os.environ.get("PANDA_ROBOT_ADDRESS", "").strip()
            if not address:
                raise ValueError("set PANDA_ROBOT_ADDRESS locally")
            sdk, robot = open_robot(limits, address)
            reset_options = {} if reset_plan is None else dict(reset_plan=reset_plan, reset_output_type=robotiq_output_type)
            run_controller(rospy, String, Trigger, TriggerResponse, sdk, robot, limits,
                           state_only=networked, robotiq_message_type=robotiq_message_type,
                           preview_adapter=preview_adapter, execute_xyz=execute_xyz,
                           robotiq_output_type=robotiq_output_type if execute_task else None, policy_hz=args.policy_hz,
                           **reset_options)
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
