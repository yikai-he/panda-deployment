#!/usr/bin/env python3
"""Read-only lab-v3 configuration check. No ROS, Franky, policy weights or hardware."""
import argparse
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from panda_deployment.cartesian_home import HOME, LAB_TASK_START
from panda_deployment.control_protocol import LAB_REACH_TASK
from panda_deployment.franky_motion import Limits, POLL_S
from panda_deployment.policy import TRAINING_TARGET_MIN_M, task_control


def check(limits, steps):
    control = task_control(LAB_REACH_TASK)
    period = control.period_ns / 1e9
    scale = control.xyz_scale_m
    diagonal = scale * math.sqrt(3)
    v, a, j = limits.dynamics.planner_axis_limits
    # From rest, integrating a(t) <= min(j*t, a) gives a displacement bound.
    # The independent speed bound still applies. Neither includes braking.
    ramp = min(period, a / j)
    rest = period - ramp
    first = min(v*period, j*ramp**3/6 + .5*j*ramp**2*rest + .5*a*rest**2)
    margins = [min(x-lo, hi-x) for x, lo, hi in zip(HOME, limits.workspace_min, limits.workspace_max)]
    errors, warnings = [], []
    if not limits.contains(HOME):
        errors.append("MA Home 在任务工作区外，lab-v3 无法授权")
    elif min(margins) < scale - 1e-12:
        warnings.append("从 Home 发出的部分满幅目标会超出任务工作区")
    if LAB_TASK_START.home_tolerance_m > limits.tracking_error_limit_m:
        errors.append("起点位置容差超过跟踪误差阈值")
    if limits.measured_ee_speed_limit_m_s is None:
        errors.append("缺少显式 measured_ee_speed_limit_m_s，lab-v3 无法启动")
    elif limits.planning_speed_warning == "single_axis_planning_speed_exceeds_measured_limit":
        warnings.append(f"单轴规划速度上限 {v*1000:g} mm/s 已高于实测合速度保护值 "
                        f"{limits.max_speed*1000:g} mm/s，运动中可能触发停止")
    elif limits.planning_speed_warning:
        warnings.append("实测速度上限低于规划合速度上限，需核对运动中是否触发监督")
    if limits.target_error_limit_m < diagonal:
        warnings.append("三轴满幅请求超过活动目标距离阈值，可能在下一次监督时触发停止")
    if first < scale:
        warnings.append("从静止开始，首周期无法走完单轴满幅请求，后续动作仍可更新目标")
    if limits.timeout <= steps*period:
        warnings.append("总运动时限未给末步周期及轮询留出余量")
    if limits.state_age_ns <= POLL_S*1e9:
        warnings.append("允许的状态间隔不大于常规轮询周期")
    return margins, first, errors, warnings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--limits", type=Path, help="仅离线检查历史文件，不影响实机固定参数")
    parser.add_argument("--steps", type=int, default=200)
    parser.add_argument("--clearance-mm", type=float, help="实测闭爪最低点至工作表面的净空 mm")
    parser.add_argument("--ee-z-mm", type=float, help="测量净空时对应的 Base EE Z 值 mm")
    args = parser.parse_args()
    if args.clearance_mm is not None or args.ee_z_mm is not None:
        if not all(v is not None and math.isfinite(v) and v > 0 for v in (args.clearance_mm, args.ee_z_mm)):
            parser.error("--clearance-mm 与 --ee-z-mm 必须共同提供有限正数")
    if args.steps < 1:
        parser.error("--steps 必须为正整数")
    print("仅离线检查 lab-v3 Reach，不连接设备，不发送动作")
    try:
        limits = (Limits.lab_reach() if args.limits is None else
                  Limits.load(args.limits, require_approved_dynamics=True, reach_only=True))
        print("任务配置" if args.limits is None else "仅离线检查文件，实机 lab-v3 不加载", limits.configuration_path)
        margins, first, errors, warnings = check(limits, args.steps)
    except (OSError, ValueError, OverflowError) as exc:
        print("配置读取失败", exc)
        return 2
    print("仅检查任务起点，不执行复位", LAB_TASK_START)
    control = task_control(LAB_REACH_TASK)
    t = control.period_ns / 1e9
    d = limits.dynamics
    print(f"{control.policy_hz} Hz，每轴 {1000*control.xyz_scale_m:g} mm，三轴合长 {1000*math.sqrt(3)*control.xyz_scale_m:.3f} mm")
    if limits.tcp_workspace is not None:
        print("fixed_closed，闭合 TCP 偏移为模型估算，需核实闭合端点、实际指垫中心与下缘净空")
        print("Base EE 范围 (m)", limits.workspace_min, limits.workspace_max)
        print("Base TCP 范围 (m)", *[tuple(round(x, 9) for x in b) for b in limits.tcp_workspace])
        print("训练目标 Z 下限 (m)", TRAINING_TARGET_MIN_M[2])
    if args.clearance_mm is not None:
        remaining = args.clearance_mm - (args.ee_z_mm - 1000 * limits.workspace_min[2])
        print(f"同一闭爪姿态、水平表面下，EE 到达 Z 下界时指尖估算净空 {remaining:.2f} mm，未计测量误差和停车距离")
        if remaining <= 0:
            errors.append("估算指尖在 EE 下界触及或穿过工作表面")
        else:
            warnings.append("估算净空不代表已验证实际下缘净空")
    elif limits.tcp_workspace is not None:
        print("指尖下缘净空未知，可用 --clearance-mm 与 --ee-z-mm 输入同一次测量")
    print("Home EE (m)", HOME, "XYZ 最近边界余量 (mm)", [round(x*1000, 3) for x in margins])
    print("规划来源", d.source, "Franky 因子 (速度, 加速度, Jerk)", d.factors)
    print("理论单轴上限 (m/s, m/s², m/s³)", d.planner_axis_limits)
    print(f"规划合量上限 {d.velocity_m_s:g} m/s，{d.acceleration_m_s2:g} m/s²，{d.jerk_m_s3:g} m/s³")
    if limits.measured_ee_speed_warning_m_s is not None:
        print(f"实测 EE 合速度超过 {limits.measured_ee_speed_warning_m_s*1000:g} mm/s 告警，"
              f"超过 {limits.max_speed*1000:g} mm/s 触发停止")
    else:
        print("实测速度上限 (m/s)", limits.measured_ee_speed_limit_m_s)
    print(f"跟踪误差阈值 {1000*limits.tracking_error_limit_m:g} mm，活动目标距离阈值 {1000*limits.target_error_limit_m:g} mm")
    print(f"静止首周期单轴位移上界 {1000*first:.4f} mm，匀速单轴每周期上界 {1000*t*d.planner_axis_limits[0]:.4f} mm")
    print(f"{args.steps} 步理想用时 {args.steps*t:g} s，总运动时限 {limits.timeout:g} s")
    for item in errors:
        print("[阻塞]", item)
    for item in warnings:
        print("[提示]", item)
    print("静态检查结束，位移上界不代表真实响应，未验证实际跟踪、碰撞或停车距离。")
    return 2 if errors else 1 if warnings else 0


if __name__ == "__main__":
    sys.exit(main())
