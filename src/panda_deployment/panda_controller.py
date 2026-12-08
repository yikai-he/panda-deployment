"""Independent Panda safety state machine for Mock and one-shot Franky motion."""

import logging
import math
import time
import uuid
from dataclasses import dataclass
from typing import Optional

from .control_protocol import (
    PERIOD_NS, MotionResult, RobotCommand, RobotMeasurement, RobotState, XYZ,
    finite_number, finite_vector, positive_int,
)
from .franky_backend import FrankyRobotBackend


@dataclass(frozen=True)
class SafetyLimits:
    workspace_min_base_m: XYZ
    workspace_max_base_m: XYZ
    max_step_m: float
    max_speed_m_s: float
    max_tracking_error_m: float
    max_state_age_ns: int
    max_command_validity_ns: int
    watchdog_timeout_ns: int

    def __post_init__(self):
        low = finite_vector(self.workspace_min_base_m, 3, "workspace_min_base_m")
        high = finite_vector(self.workspace_max_base_m, 3, "workspace_max_base_m")
        if any(a >= b for a, b in zip(low, high)):
            raise ValueError("workspace minimum must be below maximum on every axis")
        object.__setattr__(self, "workspace_min_base_m", low)
        object.__setattr__(self, "workspace_max_base_m", high)
        for field in ("max_step_m", "max_speed_m_s", "max_tracking_error_m"):
            if finite_number(getattr(self, field), field) <= 0:
                raise ValueError(f"{field} must be positive")
        for field in ("max_state_age_ns", "max_command_validity_ns", "watchdog_timeout_ns"):
            positive_int(getattr(self, field), field)
        if self.watchdog_timeout_ns <= PERIOD_NS:
            raise ValueError("watchdog_timeout_ns must exceed one policy period")

    def contains(self, point):
        return all(lo <= x <= hi for lo, x, hi in zip(self.workspace_min_base_m, point, self.workspace_max_base_m))


class MockRobotBackend:
    """Records setpoints; tests supply measurements independently to simulate lag."""

    def __init__(self, measurement=None):
        self.measurement = measurement
        self.target = None
        self.applied_count = 0
        self.stop_count = 0
        self.closed = False

    def read_measurement(self):
        return self.measurement

    def apply_target(self, command):
        if self.closed:
            raise RuntimeError("mock backend is closed")
        self.target = command
        self.applied_count += 1

    def controlled_stop(self):
        self.target = None
        self.stop_count += 1

    def close(self):
        self.closed = True


@dataclass(frozen=True)
class CommandDecision:
    accepted: bool
    reason: Optional[str] = None
    tracking_error_m: Optional[float] = None


class PandaController:
    """Single-owner controller; its event loop calls tick even without commands."""

    def __init__(self, backend, limits: SafetyLimits, *, publish_state=None, publish_result=None, logger=None):
        if type(backend) not in (MockRobotBackend, FrankyRobotBackend):
            raise ValueError("expected a MockRobotBackend or FrankyRobotBackend")
        if not isinstance(limits, SafetyLimits):
            raise ValueError("explicit safety limits are required")
        self._backend = backend
        self._hardware = type(backend) is FrankyRobotBackend
        self.limits = limits
        self.publish_state = publish_state
        self.publish_result = publish_result
        self._logger = logger if logger is not None else logging.getLogger(__name__)
        self._state_read_failed = False
        self.session_id = uuid.uuid4().hex
        self.status = "disarmed"
        self.fault_reason = None
        self._state_sequence = 0
        self._last_sequence = 0
        self._last_source_ns = 0
        self._last_clock_ns = 0
        self._last_accepted_ns = None
        self._watchdog_anchor_ns = None
        self._target = None
        self._stop_requested = False
        self._armed_at_ns = None
        self._active_command = None

    @property
    def backend(self):
        return self._backend

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()

    def _stop_backend(self):
        if not self._stop_requested:
            self._stop_requested = True
            try:
                self.backend.controlled_stop()
            except Exception:
                self.status = "fault"
                if self.fault_reason is None:
                    self.fault_reason = "controlled_stop_failed"
            finally:
                self._target = None

    def _fault(self, reason, final_error=None):
        if self.fault_reason is None:
            self.fault_reason = reason
        self.status = "fault"
        self._stop_backend()
        self._report_motion("failed", reason, final_error)

    def _report_motion(self, status, reason=None, final_error=None):
        command = self._active_command
        self._active_command = None
        if command is not None and self.publish_result is not None:
            self.publish_result(MotionResult(self.session_id, command.sequence, time.time_ns(),
                                             status, reason, final_error))

    def stop(self):
        if self.status not in ("fault", "closed"):
            self.status = "stopped"
        if self.status != "closed":
            self._stop_backend()
            if self.status == "fault":
                self._report_motion("failed", self.fault_reason)
            else:
                self._report_motion("stopped", "stop_requested")

    def close(self):
        if self.status == "closed":
            return
        try:
            self.stop()
        finally:
            self.status = "closed"
            self.backend.close()

    def _motion_fault(self, measurement):
        if not self.limits.contains(measurement.ee_position_base_m):
            return "actual_position_outside_workspace"
        if math.hypot(*measurement.cartesian_velocity_base[:3]) > self.limits.max_speed_m_s:
            return "actual_speed_limit"
        return None

    def tick(self, *, now_ns, monotonic_ns) -> RobotState:
        positive_int(now_ns, "now_ns")
        positive_int(monotonic_ns, "monotonic_ns")
        if monotonic_ns < self._last_clock_ns and self.status not in ("fault", "closed"):
            self._fault("monotonic_clock_regressed")
        self._last_clock_ns = max(self._last_clock_ns, monotonic_ns)
        measurement = None
        if self.status != "closed":
            try:
                measurement = self.backend.read_measurement()
            except Exception as exc:
                status = self.status
                active = status in ("mock_active", "armed", "moving")
                report = self._hardware and (active or not self._state_read_failed)
                self._state_read_failed = True
                try:
                    if active:
                        reason = "motion_completion_timeout" if isinstance(exc, TimeoutError) else "backend_state_failed"
                        self._fault(reason)
                finally:
                    if report:
                        self._logger.error("Franky read_measurement failed in controller status %s", status,
                                           exc_info=(type(exc), exc, exc.__traceback__))
            else:
                self._state_read_failed = False
        if self._hardware:
            now_ns = time.time_ns()
        if not isinstance(measurement, RobotMeasurement):
            measurement = None
        valid = (measurement is not None and measurement.valid
                 and 0 <= now_ns - measurement.timestamp_ns <= self.limits.max_state_age_ns)
        if self.status == "armed" and monotonic_ns - self._watchdog_anchor_ns >= self.limits.watchdog_timeout_ns:
            self.status = "disarmed"
            self._target = None
        if self.status in ("mock_active", "armed", "moving"):
            if not valid:
                self._fault("invalid_or_stale_robot_state")
            elif (self.status == "mock_active"
                  and monotonic_ns - self._watchdog_anchor_ns >= self.limits.watchdog_timeout_ns):
                self._fault("command_watchdog_timeout")
            else:
                reason = self._motion_fault(measurement)
                if (reason is None
                        and math.dist(self._target, measurement.ee_position_base_m) > self.limits.max_tracking_error_m):
                    reason = "tracking_error_limit"
                if reason is not None:
                    self._fault(reason)
                elif self.status == "moving":
                    finished = self.backend.motion_result()
                    if finished is not None:
                        reached, error = finished
                        self._target = None
                        if reached:
                            self.status = "disarmed"
                            self._report_motion("completed", final_error=error)
                        else:
                            self._fault("target_not_reached", final_error=error)
        self._state_sequence += 1
        state = RobotState(self.session_id, self._state_sequence,
                           measurement.timestamp_ns if measurement is not None else now_ns,
                           self.status, valid, measurement, self.fault_reason)
        if self.publish_state is not None:
            try:
                self.publish_state(state)
            except Exception:
                if self.status in ("mock_active", "armed", "moving"):
                    self._fault("state_publication_failed")
                raise
        return state

    def arm_hardware(self, *, now_ns, monotonic_ns) -> CommandDecision:
        if not self._hardware:
            return CommandDecision(False, "requires_franky_backend")
        if self.status != "disarmed":
            return CommandDecision(False, "controller_not_disarmed")
        state = self.tick(now_ns=now_ns, monotonic_ns=monotonic_ns)
        decision = self._arm_from_state(state, monotonic_ns)
        if decision.accepted:
            self._armed_at_ns = time.time_ns()
        return decision

    def arm_mock(self, *, now_ns, monotonic_ns) -> CommandDecision:
        if self._hardware:
            return CommandDecision(False, "hardware_requires_explicit_arm")
        if self.status != "disarmed":
            return CommandDecision(False, "controller_not_disarmed")
        state = self.tick(now_ns=now_ns, monotonic_ns=monotonic_ns)
        return self._arm_from_state(state, monotonic_ns)

    def _arm_from_state(self, state, monotonic_ns):
        if self.status != "disarmed":
            return CommandDecision(False, self.fault_reason)
        if not state.valid:
            return CommandDecision(False, "invalid_or_stale_robot_state")
        reason = self._motion_fault(state.measurement)
        if reason is not None:
            return CommandDecision(False, reason)
        self._target = state.measurement.ee_position_base_m
        self._watchdog_anchor_ns = monotonic_ns
        self.status = "armed" if self._hardware else "mock_active"
        return CommandDecision(True)

    def submit(self, command: RobotCommand, *, now_ns, monotonic_ns, arm_first_mock_command=False) -> CommandDecision:
        # A second hardware command cannot poll, replace or queue the active motion.
        if self._hardware and self.status != "armed":
            return CommandDecision(False, self.fault_reason or f"controller_{self.status}")
        state = self.tick(now_ns=now_ns, monotonic_ns=monotonic_ns)
        arm = not self._hardware and arm_first_mock_command is True and self.status == "disarmed"
        expected = "armed" if self._hardware else "mock_active"
        if self.status != expected and not arm:
            return CommandDecision(False, self.fault_reason or f"controller_{self.status}")
        if self._hardware:
            now_ns = time.time_ns()
            if time.monotonic_ns() - self._watchdog_anchor_ns >= self.limits.watchdog_timeout_ns:
                self.status, self._target = "disarmed", None
                return CommandDecision(False, "arm_window_expired")
        if not isinstance(command, RobotCommand):
            return CommandDecision(False, "invalid_command")
        if command.session_id != self.session_id:
            return CommandDecision(False, "session_mismatch")
        if command.sequence <= self._last_sequence:
            return CommandDecision(False, "duplicate_or_out_of_order_command")
        self._last_sequence = command.sequence
        if command.valid_for_ns > self.limits.max_command_validity_ns:
            return CommandDecision(False, "command_validity_limit")
        if not 0 <= now_ns - command.timestamp_ns < command.valid_for_ns:
            return CommandDecision(False, "expired_or_future_command")
        if self._hardware and command.timestamp_ns < self._armed_at_ns:
            return CommandDecision(False, "command_predates_arm")
        if command.timestamp_ns <= self._last_source_ns:
            return CommandDecision(False, "out_of_order_command_timestamp")
        self._last_source_ns = command.timestamp_ns
        if not self._hardware and self._last_accepted_ns is not None and monotonic_ns - self._last_accepted_ns < PERIOD_NS:
            return CommandDecision(False, "command_rate_limit")
        if command.target_gripper_width_m is not None:
            return CommandDecision(False, "gripper_mapping_unverified")
        if arm:
            decision = self._arm_from_state(state, monotonic_ns)
            if not decision.accepted:
                return decision
        target = command.target_ee_position_base_m
        step = math.dist(target, self._target)
        error = math.dist(target, state.measurement.ee_position_base_m)
        reason = None
        if not self.limits.contains(target):
            reason = "target_outside_workspace"
        elif step > self.limits.max_step_m:
            reason = "target_step_limit"
        elif not self._hardware and step > self.limits.max_speed_m_s * PERIOD_NS / 1e9:
            reason = "target_speed_limit"
        elif error > self.limits.max_tracking_error_m:
            reason = "tracking_error_limit"
        if reason is not None:
            self._fault(reason)
            return CommandDecision(False, reason, error if math.isfinite(error) else None)
        try:
            self.backend.apply_target(command)
        except Exception:
            self._fault("backend_apply_failed")
            return CommandDecision(False, "backend_apply_failed", error)
        self._target = target
        if self._hardware:
            self._active_command, self.status = command, "moving"
        self._last_accepted_ns = self._watchdog_anchor_ns = monotonic_ns
        return CommandDecision(True, tracking_error_m=error)
