"""One supervised, arm-only return to a fixed lab-v2 joint configuration."""

import json
import math
from dataclasses import dataclass
from typing import Tuple

from .control_protocol import finite_number, finite_vector
from .franky_motion import stationary_issue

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


def joint_motion(sdk, route):
    raise RuntimeError("Joint Home quarantined after unexpected joint motion")


def run_home(sdk, robot, limits, route, confirm, emit):
    raise RuntimeError("Joint Home quarantined after unexpected joint motion")
