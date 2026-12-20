"""One supervised, arm-only return to a fixed lab-v2 joint configuration."""

import json
import math
import time
from dataclasses import dataclass
from typing import Tuple

from .control_protocol import finite_number, finite_vector
from .franky_motion import (
    POLL_S, STOP_WAIT_S, check_sample_timing, check_state, stationary_issue, stop_motion,
)
from .franky_readonly import FrankyReadOnlyBackend

# lab_v2.json, button-open-360, Panda joints 1..7 (rad). No user-supplied target.
HOME_Q = (0.62815374, -0.44883318, -0.52131018, -2.17573692,
          -0.22251811, 1.77509805, -1.37425602)
# Panda (not FR3), https://frankarobotics.github.io/docs/robot_specifications.html
PANDA_MIN = (-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973)
PANDA_MAX = (2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973)


def positive(value, maximum, name):
    x = finite_number(value, name)
    if not 0 < x <= maximum:
        raise ValueError(f"{name} must be positive and <= {maximum:g}")
    return x


def gap(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


@dataclass(frozen=True)
class JointRoute:
    route_review: str
    joint_dynamics_factors: Tuple[float, float, float]
    min_q_rad: Tuple[float, ...]
    max_q_rad: Tuple[float, ...]
    max_tracking_error_rad: float
    home_tolerance_rad: float

    @classmethod
    def load(cls, path):
        data = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(data, dict) and "joint_dynamics_factors" not in data:
            raise ValueError("joint_dynamics_factors required in joint_home.json (velocity, acceleration, jerk)")
        if not isinstance(data, dict) or set(data) != set(cls.__annotations__):
            raise ValueError("expected exactly the fields of joint_home.example.json")
        ref = data["route_review"]
        if not isinstance(ref, str) or not ref.strip():
            raise ValueError("approved joint corridor and tool clearance review required")
        lo = finite_vector(data["min_q_rad"], 7, "min_q_rad")
        hi = finite_vector(data["max_q_rad"], 7, "max_q_rad")
        for i, (a, b, q, c, d) in enumerate(zip(PANDA_MIN, lo, HOME_Q, hi, PANDA_MAX), 1):
            if not a < b < q < c < d:
                raise ValueError(f"J{i}: corridor must contain Home inside Panda joint limits")
        tracking = positive(data["max_tracking_error_rad"], math.inf, "max_tracking_error_rad")
        tolerance = positive(data["home_tolerance_rad"], tracking, "home_tolerance_rad")
        factors = finite_vector(data["joint_dynamics_factors"], 3, "joint_dynamics_factors")
        if not all(0 < x <= 1 for x in factors):
            raise ValueError("joint_dynamics_factors must each be in (0, 1]")
        return cls(ref, factors, lo, hi, tracking, tolerance)

    def check_position(self, q):
        if any(not low <= x <= high for x, low, high in zip(q, self.min_q_rad, self.max_q_rad)):
            raise RuntimeError("joint position outside reviewed corridor")

    def check(self, sample, raw, *, resting):
        q = sample.joint_positions_rad
        desired = finite_vector(raw.q_d, 7, "q_d")
        self.check_position(q)
        self.check_position(desired)
        if gap(q, desired) > self.max_tracking_error_rad:
            raise RuntimeError("joint tracking error")
        dq = finite_vector(raw.dq_d, 7, "dq_d")
        if resting and stationary_issue(dq):
            raise RuntimeError("desired joints are not stationary")
        return desired


def joint_motion(sdk, route: JointRoute):
    import numpy as np
    target = sdk.JointState(np.asarray(HOME_Q, dtype=np.float64).reshape(7, 1))
    # Franky 0.9.1 JointMotion only binds a scalar. Use one waypoint so the
    # native joint planner can use separate velocity, acceleration and jerk factors.
    waypoint = sdk.JointWaypoint(target, sdk.ReferenceType.Absolute)
    factor = sdk.RelativeDynamicsFactor(*route.joint_dynamics_factors)
    return sdk.JointWaypointMotion([waypoint], relative_dynamics_factor=factor,
                                   return_when_finished=True)


def run_home(sdk, robot, limits, route, confirm, emit):
    raw = None

    def read():
        nonlocal raw
        raw = robot.state
        return raw

    reader = FrankyReadOnlyBackend(read)

    def snapshot(previous=None, resting=True):
        sample = reader.read_state()
        check_state(sample, raw, previous, limits, active=not resting)
        desired = route.check(sample, raw, resting=resting)
        return sample, desired

    def stationary_pair():
        first, _ = snapshot()
        time.sleep(POLL_S)
        return snapshot(first)

    def at_home(sample, desired):
        return max(gap(sample.joint_positions_rad, HOME_Q), gap(desired, HOME_Q)) <= route.home_tolerance_rad

    motion = joint_motion(sdk, route)
    if not robot.poll_motion():
        raise RuntimeError("another motion is active")
    preview, desired = stationary_pair()
    emit("preview", q_rad=preview.joint_positions_rad, q_d_rad=desired,
         ee_base_m=preview.ee_position_base_m, target_rad=HOME_Q)
    if at_home(preview, desired):
        emit("already_home")
        return
    if not confirm():
        emit("cancelled")
        return
    # Operator interaction can take arbitrarily long. Start a fresh pair after it.
    before, current = stationary_pair()
    if (gap(preview.joint_positions_rad, before.joint_positions_rad) > route.home_tolerance_rad
            or gap(desired, current) > route.home_tolerance_rad
            or math.dist(preview.ee_position_base_m, before.ee_position_base_m) > limits.preview_tolerance):
        raise RuntimeError("robot moved after preview")
    if not robot.poll_motion():
        raise RuntimeError("motion active before submission")
    check_sample_timing(before, None, limits)
    if at_home(before, current):
        emit("already_home")
        return

    deadline = time.monotonic() + limits.timeout
    joined = False
    previous = before
    settled = 0
    try:
        robot.move(motion, asynchronous=True)
        while settled < 2:
            time.sleep(POLL_S)
            sample, desired = snapshot(previous, resting=False)
            previous = sample
            if time.monotonic() >= deadline:
                raise RuntimeError("joint Home timeout")
            if not joined:
                joined = robot.poll_motion()
                continue  # count only fresh observations after SDK completion
            if (sample.robot_mode != "Idle" or stationary_issue(sample.joint_velocities_rad_s)
                    or stationary_issue(finite_vector(raw.dq_d, 7, "dq_d"))):
                settled = 0
                continue
            if not at_home(sample, desired):
                raise RuntimeError("joint Home endpoint mismatch")
            settled += 1
    except BaseException:
        try:
            _confirm_stop(sdk, robot, reader, limits, joined, emit)
        except BaseException as stop_error:
            raise RuntimeError(f"STOP UNCONFIRMED: follow site stop procedure ({stop_error})") from stop_error
        raise
    emit("completed", q_rad=sample.joint_positions_rad, ee_base_m=sample.ee_position_base_m,
         max_error_rad=gap(sample.joint_positions_rad, HOME_Q))


def _confirm_stop(sdk, robot, reader, limits, joined, emit):
    # A rejected submission or a failed poll may already have joined the worker.
    # Do not start a fresh stop trajectory on an idle robot.
    if not joined:
        try:
            joined = robot.poll_motion()
        except Exception:
            # Unknown worker state: use StopMove rather than another trajectory.
            smooth = False
        else:
            smooth = not joined
        if not joined:
            events = []
            stopped, error = stop_motion(robot, lambda *a, **k: events.append((a, k)),
                                         sdk=sdk, smooth=smooth, joint=True)
            for args, fields in events:
                emit(*args, **fields)
            if not stopped:
                raise RuntimeError("SDK thread did not exit")
            if error:
                emit("stop_sdk_error", error=str(error))
    deadline = time.monotonic() + STOP_WAIT_S
    last = None
    count = 0
    while time.monotonic() < deadline:
        time.sleep(POLL_S)
        sample = reader.read_state()
        check_sample_timing(sample, last, limits)
        last = sample
        if sample.robot_mode == "Idle" and not stationary_issue(sample.joint_velocities_rad_s):
            count += 1
            if count == 2 and time.monotonic() < deadline:
                emit("stop_confirmed")
                return
        else:
            count = 0
    raise RuntimeError("stationary Idle feedback missing")
