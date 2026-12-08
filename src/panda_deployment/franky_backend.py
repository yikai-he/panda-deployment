"""Single-owner Franky backend for persistent, one-shot Cartesian translations."""

import math
import time

from .control_protocol import RobotCommand, RobotMeasurement
from .franky_motion import (
    MIN_OBSERVED_M, ORIENTATION_TOLERANCE_RAD, check_state, check_translation, commanded_pose, landing_tolerance_m,
    make_motion, open_robot, orientation_error, planner_start, stop_motion,
)


class FrankyRobotBackend:
    def __init__(self, sdk, robot, limits):
        from .franky_readonly import FrankyReadOnlyBackend

        self._sdk = sdk
        self._robot = robot
        self.limits = limits
        self._reader = FrankyReadOnlyBackend(self._read_native)
        self._raw = None
        self._sample = None
        self._command = None
        self._joined = False
        self._start = None
        self._deadline_ns = None
        self._stop_ok = True

    @classmethod
    def connect(cls, limits, address, *, confirmed=False):
        if confirmed is not True:
            raise ValueError("exclusive FCI and unchanged collision thresholds must be confirmed")
        if not isinstance(address, str) or not address.strip():
            raise ValueError("set a local robot address")
        sdk, robot = open_robot(limits, address)
        return cls(sdk, robot, limits)

    def _read_native(self):
        self._raw = self._robot.state
        return self._raw

    def read_measurement(self):
        previous = self._sample
        self._sample = None
        if self._command is not None and not self._joined:
            self._joined = self._robot.poll_motion()
        sample = self._reader.read_state()
        check_state(sample, self._raw, previous, self.limits, active=self._command is not None and not self._joined)
        if self._command is not None:
            if time.monotonic_ns() >= self._deadline_ns:
                raise TimeoutError("motion_completion_timeout")
            if (math.dist(sample.ee_position_base_m, self._start.ee_position_base_m) > self.limits.max_step
                    or orientation_error(sample.ee_quaternion_base_xyzw, self._start.ee_quaternion_base_xyzw)
                    > ORIENTATION_TOLERANCE_RAD):
                raise ValueError("measured EE exceeded the motion bounds")
        speed = sample.estimated_cartesian_velocity_base
        if speed is None or previous is None:
            self._sample = sample
            return None
        _, commanded_orientation = commanded_pose(self._raw)
        measurement = RobotMeasurement(
            sample.host_observed_unix_ns, sample.ee_position_base_m, sample.ee_quaternion_base_xyzw,
            sample.joint_positions_rad, sample.joint_velocities_rad_s,
            speed.linear_m_s + speed.angular_rad_s, None, robot_mode=sample.robot_mode,
            commanded_ee_quaternion_base_xyzw=commanded_orientation,
        )
        self._sample = sample
        return measurement

    def apply_target(self, command):
        if self._robot is None or self._command is not None or not self._stop_ok:
            raise RuntimeError("Franky backend is unavailable for another motion")
        if not isinstance(command, RobotCommand) or command.target_gripper_width_m is not None:
            raise ValueError("expected an absolute EE target without gripper output")
        sample = self._sample
        if sample is None or sample.estimated_cartesian_velocity_base is None:
            raise ValueError("fresh stationary state required")
        check_state(sample, self._raw, None, self.limits)
        commanded, orientation = planner_start(self._raw, sample)
        if orientation_error(command.target_ee_quaternion_base_xyzw, orientation) > 1e-4:
            raise ValueError("target must hold the current commanded EE orientation")
        target = command.target_ee_position_base_m
        check_translation(sample.ee_position_base_m, commanded, target, self.limits)
        if math.dist(sample.ee_position_base_m, target) < MIN_OBSERVED_M:
            raise ValueError("target is too close to the measured EE for a one-shot motion")
        motion = make_motion(self._sdk, target, orientation, self.limits)
        check_state(sample, self._raw, None, self.limits)
        if not 0 <= time.time_ns() - command.timestamp_ns < command.valid_for_ns:
            raise ValueError("command expired before motion submission")
        self._deadline_ns = time.monotonic_ns() + int(self.limits.timeout * 1e9)
        self._start = sample
        self._command = command
        self._joined = False
        self._robot.move(motion, asynchronous=True)

    def motion_result(self):
        """Return terminal status after a fresh sample observes SDK completion."""
        if self._command is None or not self._joined or self._sample is None:
            return None
        target = self._command.target_ee_position_base_m
        error = math.dist(self._sample.ee_position_base_m, target)
        start = self._start.ee_position_base_m
        distance = math.dist(target, start)
        progress = sum((p - a) * (t - a) / distance
                       for p, a, t in zip(self._sample.ee_position_base_m, start, target))
        self._command = None
        return error <= landing_tolerance_m(distance) and progress >= distance / 4, error

    def controlled_stop(self):
        if self._command is not None:
            if not self._joined:
                self._stop_ok = stop_motion(self._robot, lambda *args, **fields: None)
            self._command = None
        if not self._stop_ok:
            raise RuntimeError("Franky stop could not be confirmed")

    def close(self):
        try:
            self.controlled_stop()
        finally:
            self._robot = None
