"""A single J7 waypoint from a vertical tool at Home XYZ. No XYZ approach."""
from dataclasses import dataclass
import math

from .control_protocol import finite_vector
from .lab_tasks import TASKS, start_xyzw
from .franky_motion import STATIONARY_JOINT_RAD_S, stationary_issue


# Panda (not FR3), https://frankarobotics.github.io/docs/robot_specifications.html
PANDA_MIN = (-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973)
PANDA_MAX = (2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973)


@dataclass(frozen=True)
class WristTransfer:
    start: tuple
    end: tuple
    source_xyzw: tuple
    measured_start: tuple
    factor: float

    @classmethod
    def plan(cls, sample, raw, cmd, quat, target, route):
        # The MA flange frame reverses Z. Positive Base yaw decreases J7.
        if target not in tuple(map(start_xyzw, TASKS)):
            raise RuntimeError("unknown wrist target")
        # Project the commanded orientation onto Base Z. Check both poses
        # against that projection so J7 never has to correct roll or pitch.
        half_yaw = math.atan2(quat[2], quat[3])
        source = (0., 0., math.sin(half_yaw), math.cos(half_yaw))
        route = route.for_wrist_start()
        if not route.at_home(sample, cmd, quat, expected_xyzw=source):
            raise RuntimeError("wrist transfer requires a vertical tool at Home XYZ")
        # Quaternion signs are arbitrary. Only preview the shortest turn,
        # and reject it if the endpoint exceeds the J7 travel range.
        delta = math.remainder(2 * (half_yaw - math.atan2(target[2], target[3])), math.tau)
        q = finite_vector(raw.q_d, 7, "q_d")
        end = (*q[:6], q[6] + delta)
        for pos in (q, end):
            cls.check_bounds(pos)
        plan = cls(q, end, source, tuple(sample.joint_positions_rad), route.wrist_factor)
        plan.check_rest(sample, raw, cmd, quat, route)
        return plan

    @staticmethod
    def check_bounds(q):
        if not all(lo + .05 < x < hi - .05 for x, lo, hi in zip(q, PANDA_MIN, PANDA_MAX)):
            raise RuntimeError("task wrist route near Panda joint limits")

    def check_axes(self, sample, raw, route, *, resting=False):
        """Check motion on both sides of the servo, before Cartesian conversion."""
        actual = sample.joint_positions_rad
        desired = finite_vector(raw.q_d, 7, "q_d")
        dq = finite_vector(raw.dq_d, 7, "dq_d")
        if resting and stationary_issue(dq):
            raise RuntimeError("wrist planner still moving")
        measured_j7 = sample.joint_velocities_rad_s[6]
        limit = route.max_angular_speed_rad_s if resting else route.wrist_angular_limit_rad_s
        measured_limit = limit if resting else route.measured_j7_limit_rad_s
        if abs(dq[6]) > limit or abs(measured_j7) > measured_limit:
            # Preserve the triggering sample. The caller handles stopping before logging.
            raise RuntimeError(
                f"task wrist velocity exceeded: robot_time_ms={sample.robot_time_ms} "
                f"measured_dq7={measured_j7!r} desired_dq7={dq[6]!r} desired_limit_rad_s={limit!r} measured_limit_rad_s={measured_limit!r} "
                f"measured_q7={actual[6]!r} desired_q7={desired[6]!r} "
                f"start_q7={self.start[6]!r} target_q7={self.end[6]!r}")
        for name, q, velocity in (("measured", actual, sample.joint_velocities_rad_s),
                                  ("desired", desired, dq)):
            self.check_bounds(q)
            speed_limit = (route.measured_j1_j6_limit_rad_s
                           if name == "measured" and not resting else STATIONARY_JOINT_RAD_S)
            for i in range(6):
                drift = q[i] - self.start[i]
                baseline = self.measured_start if name == "measured" else self.start
                if (abs(drift) > .005 or abs(q[i] - baseline[i]) > .005
                        or abs(velocity[i]) > speed_limit):
                    raise RuntimeError(f"outside task wrist joint corridor: {name} J{i+1} "
                                       f"delta={q[i]-baseline[i]:.7f} rad velocity={velocity[i]:.7f} rad/s")
            if not min(self.start[6], self.end[6]) - .005 <= q[6] <= max(self.start[6], self.end[6]) + .005:
                raise RuntimeError(f"outside task wrist joint corridor: {name} J7")
        if max(abs(a - b) for a, b in zip(actual, desired)) > .005:
            raise RuntimeError("task wrist tracking error")
        return desired

    def check_rest(self, sample, raw, cmd, quat, route):
        desired = self.check_axes(sample, raw, route, resting=True)
        self.check_path(sample, desired, cmd, quat, route, endpoint=True)

    def check_path(self, sample, desired, cmd, quat, route, *, endpoint=False):
        # Pair each EE pose with its own J7. check_axes bounds servo tracking error.
        for side, q, pos, ori in (
                ("measured", sample.joint_positions_rad, sample.ee_position_base_m, sample.ee_quaternion_base_xyzw),
                ("desired", desired, cmd, quat)):
            yaw = math.atan2(self.source_xyzw[2], self.source_xyzw[3]) + (self.start[6] - q[6]) / 2
            expected = (0., 0., math.sin(yaw), math.cos(yaw))
            if not route.matches_pose(pos, ori, expected, wrist_path=not endpoint):
                raise RuntimeError(f"wrist transfer left Home XYZ or expected yaw ({side})")

    @property
    def timeout(self):
        # Keep the supervision deadline independent of the planning factor.
        return 15 + abs(self.end[6] - self.start[6]) / .006

    def motion(self, sdk):
        import numpy as np
        self.check_bounds(self.start)
        self.check_bounds(self.end)
        if self.start[:6] != self.end[:6] or abs(self.end[6] - self.start[6]) > math.pi:
            raise RuntimeError("invalid single-axis wrist target")
        point = sdk.JointWaypoint(sdk.JointState(np.asarray(self.end).reshape(7, 1)),
                                  sdk.ReferenceType.Absolute)
        if (point.reference_type != sdk.ReferenceType.Absolute
                or not np.array_equal(point.target.position, self.end)
                or not np.array_equal(point.target.velocity, np.zeros(7))):
            raise RuntimeError("SDK wrist waypoint disagrees with preview")
        return sdk.JointWaypointMotion([point], relative_dynamics_factor=sdk.RelativeDynamicsFactor(
            self.factor, self.factor, self.factor), return_when_finished=True)
