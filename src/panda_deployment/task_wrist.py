"""A single J7 waypoint between known MA task Homes. No XYZ approach."""
from dataclasses import dataclass
import math

from .control_protocol import finite_vector
from .joint_home import PANDA_MIN, PANDA_MAX, gap
from .lab_tasks import start_xyzw
from .franky_motion import orientation_error, stationary_issue


@dataclass(frozen=True)
class WristTransfer:
    start: tuple
    end: tuple
    source_xyzw: tuple

    @classmethod
    def plan(cls, sample, raw, cmd, quat, target, route):
        # The MA flange frame reverses Z. Positive Base yaw decreases J7.
        source = next((start_xyzw(t) for t in ("reach", "hammer", "button")
                       if route.at_home(sample, cmd, quat, expected_xyzw=start_xyzw(t))), None)
        if source is None or source == target:
            raise RuntimeError("wrist transfer requires a known stationary task Home at the Home XYZ")
        delta = 2 * (math.atan2(source[2], source[3]) - math.atan2(target[2], target[3]))
        q = finite_vector(raw.q_d, 7, "q_d")
        end = (*q[:6], q[6] + delta)
        for pos in (q, end):
            cls.check_bounds(pos)
        plan = cls(q, end, source)
        plan.check(sample, raw, cmd, quat, route, resting=True)
        return plan

    @staticmethod
    def check_bounds(q):
        if not all(lo + .05 < x < hi - .05 for x, lo, hi in zip(q, PANDA_MIN, PANDA_MAX)):
            raise RuntimeError("task wrist route near Panda joint limits")

    def check(self, sample, raw, cmd, quat, route, *, resting=False):
        actual = sample.joint_positions_rad
        desired = finite_vector(raw.q_d, 7, "q_d")
        dq = finite_vector(raw.dq_d, 7, "dq_d")
        if resting and stationary_issue(dq):
            raise RuntimeError("wrist planner still moving")
        if max(abs(dq[6]), abs(sample.joint_velocities_rad_s[6])) > route.max_angular_speed_rad_s:
            raise RuntimeError("task wrist velocity exceeded")
        if gap(actual, desired) > .005:
            raise RuntimeError("task wrist tracking error")
        for q, pos, ori in ((actual, sample.ee_position_base_m, sample.ee_quaternion_base_xyzw),
                            (desired, cmd, quat)):
            self.check_bounds(q)
            if (gap(q[:6], self.start[:6]) > .005 or
                    not min(self.start[6], self.end[6]) - .005 <= q[6] <= max(self.start[6], self.end[6]) + .005):
                raise RuntimeError("outside task wrist joint corridor")
            yaw = math.atan2(self.source_xyzw[2], self.source_xyzw[3]) + (self.start[6] - q[6]) / 2
            expected = (0., 0., math.sin(yaw), math.cos(yaw))
            if not route.at_home(sample, pos, ori, expected_xyzw=expected):
                raise RuntimeError("wrist transfer left Home XYZ or expected yaw")

    @property
    def timeout(self):
        # A quarter turn cannot finish in 60 s below the Home angular speed cap.
        return 15 + abs(self.end[6] - self.start[6]) / .006

    def motion(self, sdk):
        import numpy as np
        sdk.JointPositionStopMotion()
        point = sdk.JointWaypoint(sdk.JointState(np.asarray(self.end).reshape(7, 1)),
                                  sdk.ReferenceType.Absolute)
        return sdk.JointWaypointMotion([point], relative_dynamics_factor=sdk.RelativeDynamicsFactor(
            .003, .003, .003), return_when_finished=True)
