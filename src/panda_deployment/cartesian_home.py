"""One supervised old-MA Cartesian Home, independent of ROS and the gripper."""
import json
import math
import time
from dataclasses import asdict, dataclass, fields, replace

from .control_protocol import finite_number, finite_vector
from .franky_motion import (
    ORIENTATION_TOLERANCE_RAD, POLL_S, check_sample_timing, check_state, commanded_pose,
    confirm_home_stop, orientation_error, planner_at_rest, stationary_issue,
)
from .franky_readonly import FrankyReadOnlyBackend

HOME = (0.435, -0.038, 0.149)
XYZW = (0.0, 0.0, 0.0, 1.0)
MA_FACTOR = 0.05
# Recorded old MA flange-to-EE frame in libfranka column-major order.
C = math.sqrt(0.5)
MA_F_T_EE = (C, -C, 0, 0, -C, -C, 0, 0, 0, 0, -1, 0, 0, 0, .1034, 1)


@dataclass(frozen=True)
class HomePoseLimits:
    """Start/arrival checks independent of any move back to Home."""
    max_angular_speed_rad_s: float
    home_tolerance_m: float
    home_tolerance_rad: float

    def at_home(self, sample, command, orientation):
        return (max(math.dist(p, HOME) for p in (sample.ee_position_base_m, command)) <= self.home_tolerance_m
                and max(orientation_error(q, XYZW) for q in (sample.ee_quaternion_base_xyzw, orientation))
                <= self.home_tolerance_rad)

# Candidate thresholds, not measured hardware capabilities.
MA_START = HomePoseLimits(max_angular_speed_rad_s=.016, home_tolerance_m=.001, home_tolerance_rad=.002)


@dataclass(frozen=True)
class CartesianRoute(HomePoseLimits):
    route_review: str
    workspace_min_base_m: tuple
    workspace_max_base_m: tuple

    @classmethod
    def resolve(cls, limits, path=None, review=None, *, preview=False):
        """Use a fixed MA20 profile unless an explicit legacy route was selected."""
        if path:
            if review:
                raise ValueError("choose either an explicit Home config or the built-in MA20 review")
            return cls.load(path, limits, preview=preview)
        route = cls(route_review=(review or "").strip(), workspace_min_base_m=(.415, -.058, .129),
                    workspace_max_base_m=(.455, -.018, .169), **asdict(MA_START))
        if not preview and not route.route_review:
            raise ValueError("built-in MA20 requires --home-review with the site review reference")
        if route.home_tolerance_m > limits.tracking_error_limit_m:
            raise ValueError("MA20 Home tolerance exceeds tracking error limit")
        if not all(limits.contains(point) for point in (route.workspace_min_base_m, route.workspace_max_base_m)):
            raise ValueError("MA20 must fit inside the supplied workspace")
        return route

    @classmethod
    def load(cls, path, limits, *, preview=False):
        data = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict) or set(data) != {field.name for field in fields(cls)}:
            raise ValueError("expected exactly the fields of cartesian_home.example.json")
        ref = data["route_review"]
        if preview and ref is None:
            ref = ""
        if not isinstance(ref, str) or (not preview and not ref.strip()):
            raise ValueError("Cartesian Home requires a site route review")
        lo = finite_vector(data["workspace_min_base_m"], 3, "workspace_min_base_m")
        hi = finite_vector(data["workspace_max_base_m"], 3, "workspace_max_base_m")
        if not all(a < x < b for a, x, b in zip(lo, HOME, hi)):
            raise ValueError("old MA Home must be inside the reviewed Cartesian workspace")
        speed = finite_number(data["max_angular_speed_rad_s"], "max_angular_speed_rad_s")
        pos = finite_number(data["home_tolerance_m"], "home_tolerance_m")
        angle = finite_number(data["home_tolerance_rad"], "home_tolerance_rad")
        if not (speed > 0 and 0 < pos <= limits.tracking_error_limit_m
                and 0 < angle <= ORIENTATION_TOLERANCE_RAD):
            raise ValueError("invalid angular speed or Home tolerances")
        return cls(speed, pos, angle, ref, lo, hi)

    def home_limits(self, limits):
        return replace(limits, workspace_min=self.workspace_min_base_m, workspace_max=self.workspace_max_base_m)


def factors(limits):
    return tuple(min(MA_FACTOR, f) for f in limits.dynamics.factors)


def home_motion(sdk, limits):
    return sdk.CartesianMotion(
        sdk.Affine(translation=HOME, quaternion=XYZW), sdk.ReferenceType.Absolute,
        relative_dynamics_factor=sdk.RelativeDynamicsFactor(*factors(limits)), return_when_finished=True)


def check_pose(sample, raw, limits, pose_limits: HomePoseLimits):
    frame = finite_vector(raw.F_T_EE, 16, "F_T_EE")
    if any(abs(a - b) > 1e-5 for a, b in zip(frame, MA_F_T_EE)):
        raise RuntimeError("F_T_EE differs from old MA tool frame")
    command, orientation = commanded_pose(raw)
    if not limits.contains(command):
        raise RuntimeError("commanded EE outside Cartesian Home workspace")
    if math.dist(sample.ee_position_base_m, command) > limits.tracking_error_limit_m:
        raise RuntimeError("Cartesian Home tracking error")
    if orientation_error(sample.ee_quaternion_base_xyzw, orientation) > ORIENTATION_TOLERANCE_RAD:
        raise RuntimeError("commanded and measured EE orientations disagree")
    twist = sample.estimated_cartesian_velocity_base
    if twist and math.hypot(*twist.angular_rad_s) > pose_limits.max_angular_speed_rad_s:
        raise RuntimeError("Cartesian Home angular speed exceeded")
    return command, orientation


def run_home(sdk, robot, limits, route, confirm, emit):
    if not route.route_review.strip():
        raise ValueError("Cartesian Home requires a site route review")
    limits = route.home_limits(limits)
    raw = None

    def read():
        nonlocal raw
        raw = robot.state
        return raw

    reader = FrankyReadOnlyBackend(read)

    def snapshot(previous=None, active=False):
        sample = reader.read_state()
        check_state(sample, raw, previous, limits, active=active)
        command, orientation = check_pose(sample, raw, limits, route)
        if not active and not planner_at_rest(raw, sample):
            raise RuntimeError("Cartesian planner is not at rest")
        return sample, command, orientation

    def stationary_pair():
        first, _, _ = snapshot()
        time.sleep(POLL_S)
        return snapshot(first)

    motion = home_motion(sdk, limits)
    if not robot.poll_motion():
        raise RuntimeError("another motion is active")
    start, cmd, quat = stationary_pair()
    emit("preview", ee_base_m=start.ee_position_base_m, measured_xyzw=start.ee_quaternion_base_xyzw,
         commanded_base_m=cmd, commanded_xyzw=quat, q_rad=start.joint_positions_rad,
         distance_m=math.dist(start.ee_position_base_m, HOME),
         rotation_deg=math.degrees(orientation_error(start.ee_quaternion_base_xyzw, XYZW)))
    if route.at_home(start, cmd, quat):
        emit("already_home")
        return
    if not confirm():
        emit("cancelled")
        return
    before, current, rotation = stationary_pair()
    if (math.dist(before.ee_position_base_m, start.ee_position_base_m) > limits.preview_tolerance
            or math.dist(current, cmd) > limits.preview_tolerance
            or orientation_error(before.ee_quaternion_base_xyzw, start.ee_quaternion_base_xyzw) > route.home_tolerance_rad
            or orientation_error(rotation, quat) > route.home_tolerance_rad
            or max(abs(a-b) for a, b in zip(before.joint_positions_rad, start.joint_positions_rad)) > route.home_tolerance_rad):
        raise RuntimeError("robot moved after preview")
    if not robot.poll_motion():
        raise RuntimeError("motion active before submission")
    check_sample_timing(before, None, limits)
    if route.at_home(before, current, rotation):
        emit("already_home")
        return

    deadline = time.monotonic() + limits.timeout
    previous, joined, settled = before, False, 0
    try:
        robot.move(motion, asynchronous=True)
        while settled < 2:
            time.sleep(POLL_S)
            sample, command, orientation = snapshot(previous, active=True)
            previous = sample
            if time.monotonic() >= deadline:
                raise RuntimeError("Cartesian Home timeout")
            if not joined:
                joined = robot.poll_motion()
                continue
            if (sample.robot_mode != "Idle" or stationary_issue(sample.joint_velocities_rad_s)
                    or not planner_at_rest(raw, sample)):
                settled = 0
                continue
            if not route.at_home(sample, command, orientation):
                raise RuntimeError("Cartesian Home endpoint mismatch")
            settled += 1
    except BaseException as exc:
        try:
            confirm_home_stop(sdk, robot, reader, limits, joined, emit, joint=False)
        except BaseException as stop_error:
            raise RuntimeError(f"STOP UNCONFIRMED: follow site stop procedure ({stop_error}); "
                               f"original error: {exc!r}") from stop_error
        raise
    emit("completed", ee_base_m=sample.ee_position_base_m, measured_xyzw=sample.ee_quaternion_base_xyzw,
         position_error_m=math.dist(sample.ee_position_base_m, HOME),
         orientation_error_rad=orientation_error(sample.ee_quaternion_base_xyzw, XYZW))
