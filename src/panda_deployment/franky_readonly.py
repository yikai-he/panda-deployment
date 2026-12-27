"""Read-only Franka state diagnostics, independent of the SAC command controller."""

import json
import math
import time
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Callable, Optional, Tuple

import numpy as np

from .control_protocol import ROBOT_BASE, XYZ, finite_vector
from .perception.transforms import rotation_xyzw, validate_transform


@dataclass(frozen=True)
class CartesianVelocity:
    linear_m_s: XYZ
    angular_rad_s: XYZ


@dataclass(frozen=True)
class FrankyStateSample:
    source: str
    frame_id: str
    host_observed_unix_ns: int
    host_observed_monotonic_ns: int
    robot_time_ms: Optional[int]
    ee_position_base_m: XYZ
    ee_quaternion_base_xyzw: Tuple[float, float, float, float]
    joint_positions_rad: Tuple[float, ...]
    joint_velocities_rad_s: Tuple[float, ...]
    commanded_cartesian_velocity_base: Optional[CartesianVelocity]
    estimated_cartesian_velocity_base: Optional[CartesianVelocity]
    velocity_dt_ms: Optional[int]
    velocity_unavailable_reason: Optional[str]
    robot_mode: Optional[str]
    current_errors: Optional[Tuple[str, ...]]
    last_motion_errors: Optional[Tuple[str, ...]]
    gripper_width_measured_m: Optional[float] = None
    execution_disabled: bool = True


class FrankyStateReadError(RuntimeError):
    """The source read failed or returned a malformed state."""


def _error_names(value):
    if value is None:
        return None
    if not isinstance(value, (list, tuple)):
        # Franky v0.9.1 binds Errors.__repr__ to libfranka's JSON array.
        value = json.loads(repr(value))
    if not isinstance(value, (list, tuple)) or not all(isinstance(item, str) for item in value):
        raise ValueError("expected an array of libfranka error names")
    return tuple(value)


def _pose_velocity(previous, current, dt_ms):
    dt_s = dt_ms / 1000
    linear = (current[:3, 3] - previous[:3, 3]) / dt_s
    delta = rotation_xyzw(current[:3, :3] @ previous[:3, :3].T)
    if delta[3] < 0:
        delta = -delta
    axis = delta[:3]
    sine = np.linalg.norm(axis)
    scale = 2 if sine < 1e-12 else 2 * math.atan2(sine, delta[3]) / sine
    angular = axis * (scale / dt_s)
    return CartesianVelocity(
        finite_vector(linear.tolist(), 3, "estimated linear velocity"),
        finite_vector(angular.tolist(), 3, "estimated angular velocity"),
    )


class FrankyReadOnlyBackend:
    """Read one existing source per instance, serially, with no device ownership.

    The default callable returns a Franky RobotState from an existing, authorized
    owner. For an independent check, use records from libfranka's read-only echo.
    Create a fresh backend whenever the source connects again.
    """

    def __init__(self, read_state: Callable, *, source: str = "franky_robot_state"):
        if source not in ("franky_robot_state", "libfranka_echo"):
            raise ValueError("unsupported diagnostic state source")
        self._read_state = read_state
        self._source = source
        self._previous = None

    @classmethod
    def from_existing_robot(cls, robot):
        """Borrow Robot.state without constructing, configuring or closing a Robot."""
        return cls(lambda: robot.state)

    def read_state(self) -> FrankyStateSample:
        try:
            raw = self._read_state()
            monotonic_ns = time.monotonic_ns()
            unix_ns = time.time_ns()
            if self._source == "libfranka_echo":
                if not isinstance(raw, Mapping):
                    raise ValueError("expected a libfranka state object")
                field = raw.get
            else:
                field = lambda name: getattr(raw, name, None)

            flat = finite_vector(field("O_T_EE"), 16, "O_T_EE")
            try:
                pose = validate_transform(np.asarray(flat).reshape((4, 4), order="F"))
            except ValueError as exc:
                raise ValueError(f"O_T_EE bottom row={flat[3::4]}: {exc}") from exc
            q = finite_vector(field("q"), 7, "q")
            dq = finite_vector(field("dq"), 7, "dq")
            robot_time = field("time")
            if robot_time is not None and self._source == "franky_robot_state":
                robot_time = robot_time.to_msec()
            if robot_time is not None and (type(robot_time) is not int or robot_time < 0):
                raise ValueError("robot time must be a non-negative whole number of milliseconds")

            commanded = field("O_dP_EE_c")
            if commanded is not None:
                values = finite_vector(commanded, 6, "O_dP_EE_c")
                commanded = CartesianVelocity(values[:3], values[3:])
            mode = field("robot_mode")
            if mode is not None and self._source == "franky_robot_state":
                mode = mode.name
            if mode is not None and (not isinstance(mode, str) or not mode):
                raise ValueError("robot mode must be a nonempty string")
            current_errors = _error_names(field("current_errors"))
            last_motion_errors = _error_names(field("last_motion_errors"))

            velocity, dt_ms, reason = self._estimate(pose, robot_time)
            return FrankyStateSample(
                source=self._source,
                frame_id=ROBOT_BASE,
                host_observed_unix_ns=unix_ns,
                host_observed_monotonic_ns=monotonic_ns,
                robot_time_ms=robot_time,
                ee_position_base_m=tuple(pose[:3, 3].tolist()),
                ee_quaternion_base_xyzw=tuple(rotation_xyzw(pose[:3, :3]).tolist()),
                joint_positions_rad=q,
                joint_velocities_rad_s=dq,
                commanded_cartesian_velocity_base=commanded,
                estimated_cartesian_velocity_base=velocity,
                velocity_dt_ms=dt_ms,
                velocity_unavailable_reason=reason,
                robot_mode=mode,
                current_errors=current_errors,
                last_motion_errors=last_motion_errors,
            )
        except Exception as exc:
            self._previous = None
            detail = f": {exc}" if isinstance(exc, ValueError) and str(exc).startswith("O_T_EE ") else ""
            raise FrankyStateReadError("could not read Franka state" + detail) from exc

    def _estimate(self, pose, robot_time):
        previous = self._previous
        if robot_time is None:
            self._previous = None
            return None, None, "robot_time_unavailable"
        if previous is not None and robot_time == previous[0]:
            return None, None, "robot_time_repeated"
        self._previous = (robot_time, pose)
        if previous is None:
            return None, None, "first_sample"
        dt_ms = robot_time - previous[0]
        if dt_ms < 0:
            return None, None, "robot_time_regressed"
        return _pose_velocity(previous[1], pose, dt_ms), dt_ms, None


def read_robotiq_registers(message):
    """Decode input bytes from a caller-owned ROS subscriber without commanding it."""
    observed = time.monotonic_ns()
    registers = {}
    for name in ("gACT", "gGTO", "gSTA", "gOBJ", "gFLT", "gPR", "gPO", "gCU"):
        value = getattr(message, name, None)
        if type(value) is not int or not 0 <= value <= 255:
            raise ValueError(f"{name} must be a Robotiq input byte")
        registers[name] = value
    return {
        "host_observed_monotonic_ns": observed,
        "registers": registers,
        "width_measured_m": None,
        "width_estimated_m": None,
    }
