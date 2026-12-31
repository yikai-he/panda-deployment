#!/usr/bin/env python3
"""Preview six Lab face probes or request one locally authorized out-and-back."""
import argparse
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT)]
from maintenance import panda_motion_test as motion
from panda_deployment.action_adapter import ActionAdapter
from panda_deployment.cartesian_home import HOME, XYZW, MA_START
from panda_deployment.franky_motion import Limits, orientation_error, stationary_issue
from panda_deployment.action_adapter import TRAINING_TARGET_MIN_M, TRAINING_TARGET_MAX_M

FACES = {"front": (0, 1), "back": (0, -1), "left": (1, 1),
         "right": (1, -1), "up": (2, 1), "down": (2, -1)}
MARGIN = .020
RAMP = 90
HALF = 100


class Probe:
    def __init__(self, face, distance_mm=None):
        self.face = face
        self.axis, self.sign = FACES[face]
        self.adapter = ActionAdapter.lab_reach()
        self.home = self.tcp(HOME, XYZW)
        bounds = Limits.lab_reach().tcp_workspace
        self.edge = bounds[int(self.sign > 0)][self.axis]
        self.span = abs(self.edge - self.home[self.axis])
        maximum = round((self.span - MARGIN) * 1000)
        if distance_mm is None:
            distance_mm = maximum
        if not 1 <= distance_mm <= maximum:
            raise ValueError(f"{face} 距离须在 1 至 {maximum} mm 内")
        self.distance = distance_mm / 1000
        self.hits = 0
        self.closest = math.inf

    def tcp(self, position, quaternion):
        return tuple(self.adapter.tcp_position_base(position, quaternion))

    def __len__(self):
        return 2 * HALF

    def point(self, index):
        if not 0 <= index < len(self):
            raise ValueError("步数越界")
        fraction = min(1., (index % HALF + 1) / RAMP)
        if index >= HALF:
            fraction = 1 - fraction
        goal = list(self.home)
        goal[self.axis] += self.sign * fraction * self.distance
        return goal

    def reference(self, index):
        return dict(face=self.face, goal_tcp_base_m=self.point(index),
                    measured_error_mm=self.error*1000, margin_mm=self.margin*1000,
                    consecutive_hits=self.hits)

    def action(self, index, measurement):
        tcp = self.tcp(measurement.ee_position_base_m, measurement.ee_quaternion_base_xyzw)
        goal = self.point(index)
        self.error = math.dist(goal, tcp)
        self.margin = self.sign * (self.edge - tcp[self.axis])
        self.closest = min(self.closest, self.margin)
        if not math.isfinite(self.error) or self.error > .012 or self.margin < .015:
            raise RuntimeError("TCP 偏离参考超过 12 mm 或距测试边界不足 15 mm")
        if index >= RAMP and index < HALF:
            self.hits = self.hits + 1 if self.error <= .002 else 0
        if index == HALF and self.hits < 3:
            raise RuntimeError("未连续三次到达探测点，停止测试")
        rotation = self.adapter.world_from_base[:3, :3]
        delta = rotation @ [g - p for g, p in zip(goal, tcp)]
        # No clipping or replay. A stale/lagging trajectory must not trigger catch-up.
        world = rotation @ goal + self.adapter.world_from_base[:3, 3]
        if not all(lo <= x <= hi for lo, x, hi in zip(TRAINING_TARGET_MIN_M, world, TRAINING_TARGET_MAX_M)):
            raise RuntimeError("参考超出训练范围")
        return [*(delta / self.adapter.control.xyz_scale_m).tolist(), motion.LAB_GRIPPER_ACTION]

    def verify_return(self, state, session):
        if (not isinstance(state, motion.RobotState) or state.session_id != session or not state.valid
                or state.controller_status != "disarmed" or state.fault_reason
                or not 0 <= time.time_ns() - state.timestamp_ns <= 100_000_000):
            raise RuntimeError("缺少同会话有效 disarmed 反馈")
        m = state.measurement
        error = math.dist(m.ee_position_base_m, HOME)
        if (m.robot_mode != "Idle" or stationary_issue(m.joint_velocities_rad_s)
                or error > MA_START.home_tolerance_m
                or orientation_error(m.ee_quaternion_base_xyzw, XYZW) > MA_START.home_tolerance_rad):
            raise RuntimeError(f"未确认停稳并返回 Home，EE 位置误差 {error*1000:.3f} mm")
        return dict(face=self.face, home_error_mm=error*1000, sampled_min_margin_mm=self.closest*1000,
                    target_hits=self.hits, target_tcp_base_m=self.point(HALF-1))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("face", nargs="?", choices=FACES)
    parser.add_argument("--distance-mm", type=int, help="缩短单方向行程，单位 mm")
    parser.add_argument("--execute", action="store_true", help="一次往返，另需本机授权 200 步")
    args = parser.parse_args(argv)
    if not args.face and (args.execute or args.distance_mm is not None):
        parser.error("必须指定单个方向")
    try:
        for face in ([args.face] if args.face else FACES):
            probe = Probe(face, args.distance_mm)
            print(face, "Base TCP 目标 mm", [round(x*1000, 4) for x in probe.point(HALF-1)],
                  "距边界 mm", round((probe.span-probe.distance)*1000, 3))
        print("200 步，8 Hz，要求夹爪已闭合，单方向接近后沿原轴返回 Home。")
        if not args.execute:
            print("仅离线预览，未验证可达性或净空。")
            return 0
        code, path = motion.execute(probe)
        if code:
            return code
        import rospy
        from std_msgs.msg import String
        with path.open() as log:
            session = json.loads(next(log))["data"]["session_id"]
        msg = rospy.wait_for_message(motion.HARDWARE_STATE_TOPIC, String, timeout=3)
        summary = probe.verify_return(motion.decode(msg.data), session)
        with path.open("a") as log:
            print(json.dumps(dict(event="probe_complete", data=summary, time_ns=time.time_ns())), file=log)
        print("单方向往返通过", summary)
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print("测试未通过，请核实停稳与现场状态。", exc, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
