"""Local configuration and offline preflight for an approved EE return path."""

import hashlib
import json
import math
from dataclasses import dataclass
from typing import Tuple

from .control_protocol import Quaternion, XYZ, finite_number, finite_vector, unit_quaternion
from .franky_motion import check_translation, orientation_error


@dataclass(frozen=True)
class ResetPlan:
    config_sha256: str
    entry: XYZ
    entry_tolerance_m: float
    targets: Tuple[XYZ, ...]
    orientation: Quaternion
    gripper: Tuple[int, int, int]

    @classmethod
    def load(cls, path, limits):
        source = path.read_bytes()
        data = json.loads(source)
        if not isinstance(data, dict):
            raise ValueError("reset configuration must be a JSON object")
        entry = finite_vector(data["entry_ee_position_base_m"], 3, "reset entry EE position")
        tolerance = finite_number(data["entry_tolerance_m"], "reset entry tolerance")
        if not 0 < tolerance <= limits.max_step:
            raise ValueError("reset entry tolerance must be positive and within the approved step limit")
        waypoints = data["return_waypoints_base_m"]
        if not isinstance(waypoints, list):
            raise ValueError("reset return waypoints must be a list of Robot Base XYZ positions")
        initial = finite_vector(data["initial_ee_position_base_m"], 3, "reset initial EE position")
        targets = tuple(finite_vector(point, 3, "reset waypoint") for point in waypoints) + (initial,)
        orientation = unit_quaternion(data["ee_quaternion_base_xyzw"], "reset EE orientation")
        grip = data["gripper"]
        values = tuple(grip[key] for key in ("position", "speed", "force"))
        if any(type(value) is not int or not 0 <= value <= 255 for value in values):
            raise ValueError("reset Robotiq position, speed, and force must be register bytes")
        plan = cls(hashlib.sha256(source).hexdigest(), entry, tolerance, targets, orientation, values)
        plan.validate(entry, entry, orientation, limits)
        return plan

    def validate(self, measured, commanded, orientation, limits):
        if max(math.dist(measured, self.entry), math.dist(commanded, self.entry)) > self.entry_tolerance_m:
            raise ValueError("current EE is outside the approved reset entry tolerance")
        if orientation_error(orientation, self.orientation) > 1e-4:
            raise ValueError("commanded EE orientation differs from the approved reset orientation")
        segments = []
        for index, target in enumerate(self.targets, 1):
            try:
                check_translation(measured, commanded, target, limits, allow_zero=True)
            except ValueError as exc:
                raise ValueError(f"reset segment {index}: {exc}") from exc
            segments.append({"from_measured_base_m": measured, "from_commanded_base_m": commanded,
                             "target_ee_position_base_m": target, "commanded_distance_m": math.dist(commanded, target)})
            measured = commanded = target
        return segments

    def preview(self, measured, commanded, orientation, limits):
        segments = self.validate(measured, commanded, orientation, limits)
        return {"execution_disabled": True, "frame": "robot_base", "config_sha256": self.config_sha256,
                "held_ee_quaternion_base_xyzw": orientation, "segments": segments,
                "gripper_after_return": dict(zip(("rPR", "rSP", "rFR"), self.gripper))}
