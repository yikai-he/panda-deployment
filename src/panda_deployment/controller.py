"""Panda motion admission, supervision, action conversion and controlled stop."""
from collections import deque
from enum import Enum
import logging
import math
import threading
import time
import uuid

from .cartesian_home import (
    HOME, LAB_TASK_START, check_pose, LAB_REST_SAMPLES, LAB_START_JOINT_RAD_S, REST_TRANSIENT_RAD_S,
    LAB_REST_WAIT_NS, rest_confirmed,
)
from .control_protocol import (
    ACTION_PREVIEW_TTL_NS, PUSH_TASK, REACH_TASKS, CommandReceipt, MotionResult,
    RECOVERY_NS, RobotCommand, RobotMeasurement, RobotState, decode, encode,
)
from .diagnostics import EpisodeDiagnostics, log_motion_event
from .franky_motion import (
    Limits, POLL_S, STOP_WAIT_S, cartesian_motion, check_motion_envelope, check_motion_safety,
    check_reach_target, check_robot_interlocks, check_sample_timing, check_translation,
    commanded_pose, ee_distances, landing_tolerance_m, planner_at_rest, stationary_issue,
    stop_motion, validate_cartesian_target,
)
from .final_brake import make_brake
from .franky_readonly import FrankyReadOnlyBackend
from .gripper import ROBOTIQ_MAX_WIDTH_M, gripper_feedback, gripper_width, lab_open, lab_closed
from .lab_tasks import DYNAMIC_POLICIES, LAB_POLICY_IDS, STREAM_POLICIES, SITE_LIMIT_TASKS, TASK_BY_POLICY, start_xyzw
from .perception.transforms import transform_point

ARM_WINDOW_NS = 10_000_000_000
COMMAND_TTL_NS = 1_000_000_000
XYZ_HEARTBEAT_TIMEOUT_NS = 500_000_000
MEASURED_POLICIES = (*REACH_TASKS, *STREAM_POLICIES)


def load_lab_controller(task, site):
    """Bind the selected task, EE geometry and explicitly approved site limits."""
    from panda_deployment.action_adapter import ActionAdapter

    if task == "reach":
        if site is not None:
            raise ValueError("Reach uses fixed limits")
        limits = Limits.lab_reach()
        validate_lab_start(limits)
        return ActionAdapter.lab_reach(), limits
    if task not in SITE_LIMIT_TASKS:
        raise ValueError("Select a Lab-v3 object task and its hardware limits")
    limits = Limits.lab_task(task) if site is None else Limits.load(site, object_task=task)
    validate_lab_start(limits)
    adapter = ActionAdapter.lab_task(task, tcp_offset_ee_m=limits.tcp_offset_ee_m,
                                     pad_offsets_by_width_m=limits.pad_offsets_by_width_m)
    if adapter.pads:
        adapter.pads.offset(0.)
        adapter.pads.offset(ROBOTIQ_MAX_WIDTH_M)
        limits.check_tcp(HOME, start_xyzw(task), "Lab-v3 Home")
    adapter.execution_task = adapter.policy_task
    return adapter, limits


def validate_lab_start(limits):
    """Admission checks for the current pose, without planning a reset."""
    if not limits.contains(HOME):
        raise ValueError(f"MA Home EE {HOME} outside task workspace {limits.workspace_min}..{limits.workspace_max}")
    if limits.measured_ee_speed_limit_m_s is None:
        raise ValueError("lab-v3 requires explicit measured_ee_speed_limit_m_s")
    if LAB_TASK_START.home_tolerance_m > limits.tracking_error_limit_m:
        raise ValueError("lab-v3 start tolerance exceeds tracking error limit")


def within_ttl(now_ns, stamp_ns, ttl_ns):
    """Caller supplies both stamps from the same clock. Upper endpoint is exclusive."""
    return 0 <= now_ns - stamp_ns < ttl_ns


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
        self.pause_started = self.pause_sequence = self.pause_position = None
        self.pause_heartbeat = self.pause_anchor = 0
        self.pause_grip_ready = True
        self.resetting = False
        self.contact_trace = None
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
        if self.contact_trace is not None:
            try:
                self.contact_trace.capture(self, time.monotonic_ns(), time.time_ns())
            except Exception:
                self.contact_trace = None
                self.log.exception("Contact trace disabled")
        return self.raw

    def receive_gripper(self, message):
        sample = gripper_feedback(message)
        with self.gripper_lock:
            self.gripper_sample = sample
            diag = self.diagnostics
            if (self.contact_trace is not None and diag.open and diag.policy in DYNAMIC_POLICIES
                    and isinstance(sample, dict)):
                diag.gripper_feedback.append(sample)

    def _gripper_width(self):
        with self.gripper_lock:
            sample = self.gripper_sample
        dynamic = getattr(self.limits, "pad_offsets_by_width_m", None) is not None
        now = time.monotonic_ns()
        policy = self.diagnostics.policy if self.diagnostics.open else None
        width = gripper_width(sample, now, dynamic=dynamic, policy=policy)
        if dynamic and self.diagnostics.open:
            info = sample if isinstance(sample, dict) else {}
            registers = info.get("registers", {})
            if width is None or registers.get("gPO", 0) >= 229:
                self.diagnostics.record_opening(now, info, width)
        return width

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
            if self.diagnostics.open and self.diagnostics.policy in MEASURED_POLICIES:
                if self.diagnostics.policy in DYNAMIC_POLICIES:
                    self.diagnostics.peak_tracking_m = max(
                        self.diagnostics.peak_tracking_m, math.dist(sample.ee_position_base_m, self.commanded_position))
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
            if (self.contact_trace is not None and self.diagnostics.open
                    and self.diagnostics.policy == LAB_POLICY_IDS["hammer"]):
                self.contact_trace.observe_hammer(sample, self.diagnostics)

    def state(self):
        self.sequence += 1
        stamp = self.measurement.timestamp_ns if self.measurement is not None else time.time_ns()
        return RobotState(self.session_id, self.sequence, stamp, self.status, self.measurement is not None,
                          self.measurement, self.fault_reason)

    def _rest_issue(self):
        if not planner_at_rest(self.raw, self.sample):
            return "commanded Cartesian velocity or acceleration not at rest"
        limit = REST_TRANSIENT_RAD_S if self.pause_started is not None else LAB_START_JOINT_RAD_S
        return stationary_issue(self.sample.joint_velocities_rad_s, limit=limit)

    def _record_rest(self):
        issue = self._rest_issue()
        if issue:
            self.rest_issue = issue
            self.rest_samples.clear()
            return
        # Only pause recovery retains a stricter final sample than the peak.
        strict_issue = (stationary_issue(self.sample.joint_velocities_rad_s)
                        if self.pause_started is not None else None)
        self.rest_samples.append(strict_issue is None)
        if strict_issue:
            self.rest_issue = strict_issue

    def _rest_confirmed(self):
        return rest_confirmed(self.rest_samples)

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
            if policy in LAB_POLICY_IDS.values():
                validate_lab_start(self.limits)
                cmd, quat = check_pose(self.sample, self.raw, self.limits, LAB_TASK_START)
                expected = start_xyzw(TASK_BY_POLICY[policy])
                if not LAB_TASK_START.at_home(self.sample, cmd, quat, expected_xyzw=expected):
                    return "lab_reach_not_at_home"
                issue = self._rest_issue()
                if self.status == "armed" and self.rest_deadline is not None and time.monotonic_ns() >= self.rest_deadline:
                    issue = issue or self.rest_issue or "stationary confirmation timed out"
                if issue or (self.status == "armed" and not self._rest_confirmed()):
                    self.rest_issue = issue or self.rest_issue or "insufficient consecutive stationary samples"
                    return "lab_reach_not_stationary"
                if policy in DYNAMIC_POLICIES:
                    if not lab_open(self.gripper_sample, time.monotonic_ns()):
                        return "dynamic_start_requires_open_gripper"
                elif not lab_closed(self.gripper_sample, time.monotonic_ns()):
                    return "lab_reach_gripper_not_closed"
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
        if policy in LAB_POLICY_IDS.values():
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
        reach_stream = stream and policy_task in MEASURED_POLICIES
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
            if self.pause_started is not None and (
                    self.pause_sequence is None or now - self.pause_started >= RECOVERY_NS
                    or now - self.pause_heartbeat >= XYZ_HEARTBEAT_TIMEOUT_NS or now >= self.deadline_ns):
                return self._rejected(command, "perception_recovery_expired", requested_distance)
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

    def registration_hold(self, now, anchor):
        # The ROS loop authenticates the session and anchor before calling this.
        if self.pause_started is None:
            self.pause_started = now
            self.rest_samples.clear()
            self.log.warning("Perception pause: braking, automatic resume possible")
            if not self.joined:
                self.robot.move(self.sdk.CartesianPoseStopMotion(), asynchronous=True)
        self.pause_anchor = anchor
        self.pause_heartbeat = now

    def _supervise_pause(self):
        now = time.monotonic_ns()
        if now - self.pause_started >= RECOVERY_NS:
            self.stop("perception_recovery_timeout")
            return
        if self.pause_position is None and now - self.pause_started >= int(STOP_WAIT_S * 1e9):
            self.stop("controlled_stop_not_stationary")
            return
        if not self.joined:
            self.poll_motion()
            return  # require fresh samples after the stop command joins
        if self.sample.robot_mode != "Idle":
            raise RuntimeError(f"Expected Idle after perception stop, got {self.sample.robot_mode}")
        issue = self._rest_issue()
        if issue:
            raise RuntimeError(f"Robot not stationary after perception stop ({issue})")
        self._record_rest()
        if self.pause_position is None:
            if self._rest_confirmed():
                self.pause_position = self.sample.ee_position_base_m
                self.log.info("Perception pause: arm stationary")
        elif not self._rest_confirmed():
            raise RuntimeError(f"Lost stationary confirmation during pause ({self.rest_issue})")
        else:
            drift = math.dist(self.pause_position, self.sample.ee_position_base_m)
            if drift > self.limits.preview_tolerance:
                raise RuntimeError(f"EE drift during pause ({drift*1000:.3f} > "
                                   f"{self.limits.preview_tolerance*1000:.3f} mm)")
        if self.pause_position is not None and self.pause_grip_ready and self.pause_sequence is None:
            self.pause_sequence = self.sequence + 1
            self.submitted_target_ee_base_m = None
            self.log.warning("Perception pause confirmed, awaiting fresh observations")

    def _supervise_active(self, stream, policy_task):
        """Check motion before polling. Only a completed one-shot needs landing evaluation."""
        actual = self.sample.ee_position_base_m
        check_motion_safety(self.sample, self.raw, self.limits,
                            active=not stream or not self.joined or self.finishing_task)
        if stream and policy_task in MEASURED_POLICIES:
            commanded, _ = commanded_pose(self.raw)
            tracking_error = math.dist(actual, commanded)
            if tracking_error > self.limits.tracking_error_limit_m:
                self.log.warning("Reach measured-to-commanded EE tracking error %.6g exceeds %.6g m",
                                 tracking_error, self.limits.tracking_error_limit_m)
                self.diagnostics.fail("tracking_error_limit", "measured_to_commanded_ee_m > tracking_error_limit_m")
                self.stop("tracking_error_limit")
                return
        target = self.command.target_ee_position_base_m
        if stream and policy_task in MEASURED_POLICIES:
            # Capture the offending sample even if the existing envelope check stops the stream.
            self.diagnostics.reversal_sample(math.dist(actual, target))
        active_distance = check_motion_envelope(self.sample, self.start, target, self.limits, stream=stream)

        if self.pause_started is not None:
            self._supervise_pause()
            return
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
            if policy_task in MEASURED_POLICIES:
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
                if policy_task in LAB_POLICY_IDS.values():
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
            detail = None
            diag = self.diagnostics
            if (status == "failed" and diag.open and diag.policy in LAB_POLICY_IDS.values()
                    and diag.failure and diag.failure[1] != reason):
                text = str(diag.failure[1])
                detail = "".join(c if c.isprintable() else " " for c in text[:512]).strip() or None
            self.publish_result(MotionResult(self.session_id, command.sequence, time.time_ns(), status, reason, error,
                                             *grip, detail=detail))

    def _summary(self, stage, reason, *, snapshot=None, requested=False, confirmed=None):
        if not self.diagnostics.open:
            return
        if snapshot is None:
            snapshot = (time.monotonic_ns(), time.time_ns(), self.raw, self.gripper_sample)
        now, stamp, raw, gripper = snapshot
        if self.contact_trace is not None:
            try:
                self.contact_trace.finish(self, now, stage, reason, requested, confirmed)
            except Exception:
                self.contact_trace = None
                self.log.exception("Contact trace disabled")
        self.diagnostics.emit(self.log, now=now, timestamp=stamp, sample=self.sample, raw=raw,
                              commanded=self.commanded_position, gripper=gripper, limits=self.limits,
                              submitted_target=self.submitted_target_ee_base_m,
                              stage=stage, reason=reason, status=self.status,
                              stop_requested=requested, stop_confirmed=confirmed)

    def _brake_sample(self, previous):
        sample = self.reader.read_state()
        check_sample_timing(sample, previous, self.limits)
        check_motion_safety(sample, self.raw, self.limits, active=True)
        commanded, _ = commanded_pose(self.raw)
        if math.dist(sample.ee_position_base_m, commanded) > self.limits.tracking_error_limit_m:
            raise RuntimeError("tracking error during final stop")
        check_motion_envelope(sample, self.start, self.command.target_ee_position_base_m,
                              self.limits, stream=True)
        return sample

    def _interrupt_motion(self, fault, task_finished, *, window_check=None):
        """Poll before interrupting a stream. Stationarity is checked separately."""
        if self.streaming and self.command is not None and not self.joined and not task_finished:
            try:
                self.poll_motion()
            except Exception:
                self.fault_reason = self.fault_reason or "motion_supervision_failed"
        if self.command is not None and not self.joined:
            # A finite last target or a hardware fault goes directly to StopMove when interrupted.
            smooth = self.streaming and not self.finishing_task and self.fault_reason is None
            window = window_check is not None
            normal_end = smooth and window and self.pause_started is None
            self.log_termination("interrupt", level=logging.WARNING,
                                 reason="final_brake" if normal_end else fault or "stop_requested")
            previous = self.sample

            def supervise():
                nonlocal previous
                previous = self._brake_sample(previous)
                issue = window_check()
                if issue and issue != "gripper_pending":
                    raise RuntimeError(issue)

            self.joined, sdk_error = stop_motion(
                self.robot, lambda event, **fields: self.log_termination(event, level=logging.WARNING, **fields),
                final_brake=(lambda: make_brake(self.sdk, self.limits)) if normal_end else None,
                supervise=supervise if normal_end else None,
                sdk=self.sdk, smooth=smooth, attempts=1 if self.streaming else 2,
                smooth_pending=smooth and self.pause_started is not None,
                fail_on_smooth_timeout=window or self.pause_started is not None,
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
        # Normal dynamic windows brake the arm on schedule. Only defer the
        # finger stop on this path, never on a fault or manual interruption.
        defer_grip = window and diag.policy in DYNAMIC_POLICIES and not fault

        def finish_grip():
            try:
                return self.stop_gripper()
            except Exception as exc:
                diag.fail("robotiq_stop_unconfirmed", exc)
                self.log.exception("Robotiq task stop failed")
                return "stop_unconfirmed", None

        if self.streaming and not defer_grip:
            grip = finish_grip()
        if self.fault_reason is None:
            self.fault_reason = fault
        if grip[0] == "stop_unconfirmed":
            diag.fail("robotiq_stop_unconfirmed")
            self.fault_reason = self.fault_reason or "robotiq_stop_unconfirmed"
        if diag.open and diag.warnings and self.finishing_task:
            diag.final_joined = self.joined if diag.final_submitted else None
            diag.final_idle = self.final_idle_confirmed
        interrupt_failed = self._interrupt_motion(fault, task_finished, window_check=window_check) is False
        if interrupt_failed:
            confirmed = False
        if task_finished:
            error = math.dist(self.sample.ee_position_base_m, self.command.target_ee_position_base_m)
        elif accepted and self.streaming and self.joined and fault != "controlled_stop_not_stationary":
            deadline = time.monotonic() + STOP_WAIT_S
            previous_ms = self.sample.robot_time_ms if self.sample is not None else -1
            try:
                while time.monotonic() < deadline:
                    if window:
                        sample = self._brake_sample(None)
                    else:
                        sample = self.reader.read_state()
                        check_sample_timing(sample, None, self.limits)
                        check_robot_interlocks(sample, self.raw, self.limits, active=True)
                    if (sample.robot_time_ms > previous_ms and sample.robot_mode == "Idle"
                            and stationary_issue(sample.joint_velocities_rad_s) is None):
                        confirmed = not interrupt_failed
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
        end_reason = "task_step_limit"
        if window:
            # Join may block. Recheck the sender, local stop and fixed-closed feedback
            # before reporting completion or allowing another authorization.
            try:
                issue = None
                if confirmed and not interrupt_failed:
                    issue = window_check()
                    while defer_grip and issue == "gripper_pending":
                        time.sleep(POLL_S)
                        previous = sample
                        sample = self.reader.read_state()
                        check_sample_timing(sample, previous, self.limits)
                        check_motion_safety(sample, self.raw, self.limits, active=True)
                        if sample.robot_mode != "Idle" or stationary_issue(sample.joint_velocities_rad_s):
                            raise RuntimeError("arm lost stationary confirmation during final gripper wait")
                        commanded, _ = commanded_pose(self.raw)
                        if math.dist(sample.ee_position_base_m, commanded) > self.limits.tracking_error_limit_m:
                            raise RuntimeError("tracking error during final gripper wait")
                        check_motion_envelope(sample, self.start, self.command.target_ee_position_base_m,
                                              self.limits, stream=True)
                        issue = window_check()
            except Exception as exc:
                confirmed = False
                issue = "controlled_stop_state_failed"
                diag.fail(issue, exc)
            if defer_grip:
                grip = finish_grip()
            if confirmed is not True or interrupt_failed:
                confirmed = False
                issue = self.fault_reason or issue or "controlled_stop_failed"
            elif grip[0] == "stop_unconfirmed" and issue == "stop_requested":
                issue = "robotiq_stop_unconfirmed"
            elif not issue and grip[0] != "at_target" and not (diag.policy in DYNAMIC_POLICIES and grip[0] == "closing_contact"):
                issue = "robotiq_stop_unconfirmed"
            if issue and issue != "stop_requested":
                diag.fail(issue)
                self.fault_reason = self.fault_reason or issue
            horizon = issue is None and self.fault_reason is None
            diag.window_geometry = diag.geometry(self.sample)
        if (confirmed and not interrupt_failed and snapshot and not task_finished
                and (diag.warnings or diag.policy in DYNAMIC_POLICIES)):
            diag.stop_observation(self.sample, sample, snapshot[0])
        if diag.open and diag.warnings and (task_finished or (confirmed and not interrupt_failed)):
            diag.endpoint(sample)
        if accepted and self.streaming:
            self.log_termination("complete" if not self.fault_reason else "failed",
                                 sample=sample,
                                 level=logging.ERROR if self.fault_reason else logging.INFO,
                                 sequence=self.command.sequence,
                                 reason=self.fault_reason or (end_reason if horizon else "stop_requested"))
        self.finishing_task = False
        self.final_idle_confirmed = False
        self.pause_started = self.pause_sequence = self.pause_position = None
        self.status = "fault" if self.fault_reason else ("disarmed" if horizon else "stopped")
        if not accepted:
            self.command = None
        elif self.fault_reason:
            self._finish("failed", self.fault_reason, error, grip)
        else:
            self._finish("stopped", end_reason if horizon else "stop_requested", error, grip)
        self._summary(stage, self.fault_reason or (end_reason if horizon else "stop_requested"),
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
                    lab = adapter.policy_task in LAB_POLICY_IDS.values()
                    reach = lab or adapter.policy_task in MEASURED_POLICIES
                    if lab and controller.mode == ExecutionMode.PREVIEW:
                        width = controller.measurement.gripper_width_m
                        if adapter.pads is None and width != 0:
                            raise ValueError("Lab preview requires closed gripper feedback")
                    candidate = adapter.preview(request.action,
                                                measurement=controller.measurement if reach else measurement,
                                                dynamic_tcp_workspace=getattr(controller.limits, "dynamic_tcp_workspace", None),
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
    reach = adapter.policy_task in MEASURED_POLICIES
    if reach:
        reply.update(observation_tcp_world_m=None, submission_tcp_world_m=None, commanded_tcp_world_m=None,
                     requested_xyz_m=None, target_tcp_world_m=None)
    if request.session_id != controller.session_id:
        reply["rejection_reason"] = "controller_session_mismatch"
    elif (request.policy_task or PUSH_TASK) != adapter.policy_task:
        reply["rejection_reason"] = "policy_task_mismatch"
    elif adapter.policy_task in STREAM_POLICIES and (
            request.finish is not None or not adapter.matches_geometry(request)):
        reply["rejection_reason"] = "policy_tcp_or_action_mismatch"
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
                    width = observation.gripper_width_m if field == "observation_tcp_world_m" else measurement.gripper_width_m
                    tcp_base = adapter.tcp_position_base(*pose, width=width)
                    if tcp_base is None:
                        raise ValueError("EE-to-TCP offset is required for Reach execution")
                    reply[field] = transform_point(adapter.world_from_base, tcp_base).tolist()
            candidate = adapter.preview(request.action, measurement=measurement,
                                        commanded_orientation=measurement.commanded_ee_quaternion_base_xyzw,
                                        dynamic_tcp_workspace=(controller.limits.dynamic_tcp_workspace if adapter.pads else None),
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
            if arm_submitted and getattr(controller, "contact_trace", None) is not None:
                controller.contact_trace.target = candidate.candidate_target_base_m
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
