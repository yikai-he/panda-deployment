#!/usr/bin/env python3
"""OptiPlex-only, one explicitly authorized lab-v3 motion test. Default preview only."""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT)]
from panda_deployment.policy import LAB_GRIPPER_ACTION
from panda_deployment.control_protocol import (
    ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_RESULT_TOPIC, HARDWARE_RESULT_TOPIC, HARDWARE_STATE_TOPIC,
    LAB_REACH_TASK, ActionPreview, MotionResult, RobotState, decode, encode,
)

CHANNEL = Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}") / "panda-action-xyz.sock"


def request_stop():
    """Use the controller's local revoke channel, independent of ROS and Franky."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
        sock.settimeout(.1)
        sock.sendto(b"stop", str(CHANNEL))
    print("已发送软件停止请求，尚未确认停稳。请核对控制端反馈。", file=sys.stderr, flush=True)


def pattern(axis, zero):
    # Base +X -> world +Y, Base +Y -> world -X. Require a pre-closed gripper.
    direction = {"x": (0, .1, 0), "y": (-.1, 0, 0), "z": (0, 0, .1)}[axis]
    signs = [0, 0] if zero else [1, 1, 1, -1, -1, -1, 0, 0]
    return [[*(sign * x for x in direction), LAB_GRIPPER_ACTION] for sign in signs]


# (Base X offset from first measured TCP in mm, number of decisions).
PROFILES = {
    64: ((0, 2), (10, 15), (-10, 30), (0, 17)),
    200: ((0, 2), (10, 19), (-10, 40), (10, 40), (-10, 40), (10, 40), (0, 19)),
}


class SpeedTest:
    def __init__(self, steps):
        from panda_deployment.action_adapter import ActionAdapter

        self.adapter = ActionAdapter.lab_reach()
        self.scale = self.adapter.control.xyz_scale_m
        self.offsets = [x for x, count in PROFILES[steps] for _ in range(count)]
        self.origin = None

    def __len__(self):
        return len(self.offsets)

    def reference(self, index):
        return dict(base_x_offset_mm=self.offsets[index],
                    tcp_offset_ee_m=self.adapter.tcp_offset_in_ee.tolist())

    def action(self, index, measurement):
        import numpy as np

        tcp = self.adapter.tcp_position_base(measurement.ee_position_base_m,
                                             measurement.ee_quaternion_base_xyzw)
        if self.origin is None:
            self.origin = np.array(tcp)
        goal = self.origin + [self.offsets[index] / 1000, 0, 0]
        delta = self.adapter.world_from_base[:3, :3] @ (goal - tcp)
        return [*np.clip(delta / self.scale, -1, 1).tolist(), LAB_GRIPPER_ACTION]


def analyze(path):
    """Report observed samples only, including the end of the last motion."""
    import numpy as np

    receipts, states = [], []
    references = []
    requests = 0
    result = {}
    with path.open(encoding="utf-8") as log:
        for line in log:
            row = json.loads(line)
            event, data = row["event"], row["data"]
            if event == "reference":
                references.append(data["base_x_offset_mm"])
            elif event == "request":
                requests += 1
            elif event == "state" and requests:
                states.append(data)
            elif event == "receipt" and data.get("accepted"):
                receipts.append((row.get("monotonic_ns", row["time_ns"]), data))
            elif event == "result":
                result = data
    print("接纳/请求", len(receipts), "/", requests, "结束", result.get("status", "缺少结果"),
          result.get("reason", ""))
    speeds = [1000 * math.hypot(*s["cartesian_velocity_base"][:3])
              for s in states if s.get("cartesian_velocity_base") is not None]
    if speeds:
        print(f"EE 采样速度 mm/s  均值 {np.mean(speeds):.3f}  P95 {np.percentile(speeds,95):.3f}"
              f"  峰值 {max(speeds):.3f}  样本 {len(speeds)}")
    if len(receipts) < 2:
        print("接纳不足两步，无法比较相邻回执")
        return
    times, rows = zip(*receipts)
    intervals = np.diff(times) / 1e9
    if np.all(intervals > 0):
        print(f"回执频率 {1/intervals.mean():.2f} Hz，最大间隔 {intervals.max()*1000:.1f} ms")

    def points(key):
        return np.asarray([r[key] for r in rows], dtype=float) * 1000

    def lengths(vectors):
        return np.linalg.norm(vectors, axis=1)

    requested = lengths(points("requested_xyz_m"))
    commanded = lengths(np.diff(points("commanded_tcp_world_m"), axis=0))
    tcp = points("submission_tcp_world_m")
    measured = lengths(np.diff(tcp, axis=0))
    print(f"相邻回执 {len(intervals)} 段 TCP 平均长度 mm  请求 {requested[:-1].mean():.3f}"
          f"  指令位移 {commanded.mean():.3f}  实测位移 {measured.mean():.3f}")
    print(f"最大请求长度 {requested.max():.3f} mm，接纳时最大 EE 跟踪误差"
          f" {max(r['measured_to_commanded_ee_m'] for r in rows)*1000:.3f} mm")
    if len(references) >= len(rows) and np.all(intervals > 0):
        # Lab-v3 world Y is Base X plus a constant.
        start = 0
        for end in range(1, len(rows)):
            if references[end] != references[start] or end == len(rows)-1:
                dx = tcp[end, 1] - tcp[start, 1]
                duration = (times[end]-times[start]) / 1e9
                print(f"第 {start+1}–{end} 步  参考 X {references[start]:+g} mm"
                      f"  TCP 净位移 X {dx:+.2f} mm  平均 X 速度 {dx/duration:+.2f} mm/s")
                start = end


def stream(ros, string, actions, log, cancel):
    from panda_deployment.policy import task_control
    period = task_control(LAB_REACH_TASK).period_ns / 1e9
    states, replies, results = deque(maxlen=1), deque(maxlen=8), deque(maxlen=8)
    endpoints = []
    waiting = False
    terminal = False
    session = pending = None
    accepted = 0
    sent = set()
    speeds, gaps = [], []
    next_send = 0
    deadline = time.monotonic() + 5

    def record(kind, data):
        print(json.dumps(dict(time_ns=time.time_ns(), monotonic_ns=time.monotonic_ns(),
                              event=kind, data=data), allow_nan=False),
              file=log, flush=True)

    try:
        for topic, queue in ((HARDWARE_STATE_TOPIC, states), (ACTION_PREVIEW_RESULT_TOPIC, replies),
                             (HARDWARE_RESULT_TOPIC, results)):
            endpoints.append(ros.Subscriber(topic, string, lambda msg, q=queue: q.append(msg.data), queue_size=8))
        code, _, graph = ros.get_master().getSystemState()
        if code != 1 or dict(graph[0]).get(ACTION_PREVIEW_TOPIC):
            raise RuntimeError("无法确认测试独占动作话题，请检查其他动作发送端")
        pub = ros.Publisher(ACTION_PREVIEW_TOPIC, string, queue_size=1)
        endpoints.append(pub)
        while not ros.is_shutdown():
            if cancel():
                raise KeyboardInterrupt
            now = time.monotonic()
            if now >= deadline:
                raise RuntimeError("等待连接、授权、动作回执或结束结果超时")
            while replies:
                row = json.loads(replies.popleft())
                if (pending is None or row.get("session_id") != session
                        or row.get("request_id") != pending.request_id
                        or row.get("state_sequence") != pending.state_sequence):
                    continue
                record("receipt", row)
                if (accepted == 0 and row.get("xyz_receipt") is True and row.get("accepted") is False
                        and row.get("rejected_before_motion") is True and row.get("arm_submitted") is False
                        and row.get("final_controller_state") == "fault"):
                    terminal = True
                    print("首步在运动提交前被拒绝，控制器已锁定 fault。", row.get("rejection_reason"),
                          row.get("failed_check") or "", file=sys.stderr)
                    return 2
                if row.get("xyz_receipt") is not True or row.get("accepted") is not True:
                    raise RuntimeError(f"动作未接纳 {row.get('rejection_reason')}")
                gap = row.get("measured_to_commanded_ee_m")
                if gap is not None:
                    gaps.append(gap)
                accepted += 1
                if row.get("task_steps_remaining") != len(actions) - accepted:
                    raise RuntimeError("授权步数与测试不匹配")
                pending = None
                deadline = now + (10 if accepted == len(actions) else .45)
            while results:
                result = decode(results.popleft())
                if (not isinstance(result, MotionResult) or result.session_id != session
                        or result.command_sequence not in sent):
                    continue
                record("result", vars(result))
                print("控制器结果", result.status, result.reason)
                if result.status == "failed":
                    terminal = True
                    raise RuntimeError("控制器故障，请核对现场停止状态")
                if result.status == "stopped" and result.reason == "stop_requested":
                    terminal = True
                    return 1
                if (result.status == "stopped" and result.reason == "task_step_limit"
                        and result.command_sequence == max(sent) and accepted == len(actions)):
                    terminal = True
                    if speeds and gaps:
                        print(f"采样峰值速度 {max(speeds)*1000:.3f} mm/s，"
                              f"接纳时最大跟踪误差 {max(gaps)*1000:.3f} mm")
                    return 0
                raise RuntimeError("未得到匹配的末步结束结果")
            connected = all(endpoint.get_num_connections() == 1 for endpoint in endpoints)
            if waiting and not connected:
                raise RuntimeError("ROS 连接数量变化")
            if connected and states:
                state = decode(states.popleft())
                if not isinstance(state, RobotState) or not state.valid:
                    raise RuntimeError("控制器状态无效")
                if not 0 <= time.time_ns() - state.timestamp_ns <= 100_000_000:
                    raise RuntimeError("控制器状态过期")
                if session is None:
                    if state.controller_status != "disarmed" or state.measurement.robot_mode != "Idle":
                        raise RuntimeError("必须从 disarmed / Idle 开始")
                    session = state.session_id
                    waiting = True
                    deadline = now + 60
                    print(f"就绪，等待另一终端本地授权 {len(actions)} 步。回车或 Ctrl+C 请求停止。", flush=True)
                if state.session_id != session:
                    raise RuntimeError("控制器会话发生变化")
                speed = state.measurement.cartesian_velocity_base
                if sent and speed is not None:
                    speeds.append(math.hypot(*speed[:3]))
                record("state", dict(vars(state.measurement), sequence=state.sequence,
                                     controller_status=state.controller_status, session_id=state.session_id))
                if state.controller_status in ("stopped", "fault", "closed"):
                    raise RuntimeError(f"控制器已中断 {state.controller_status} {state.fault_reason}")
                expected = "moving" if sent else "armed"
                if (pending is None and accepted < len(actions) and now >= next_send
                        and state.controller_status == expected and state.sequence > max(sent, default=0)):
                    if hasattr(actions, "action"):
                        action = actions.action(accepted, state.measurement)
                        record("reference", dict(step=accepted+1, **actions.reference(accepted)))
                    else:
                        action = actions[accepted]
                    pending = ActionPreview(session, state.sequence, uuid.uuid4().hex,
                                            action, True, True, LAB_REACH_TASK)
                    sent.add(state.sequence)
                    record("request", vars(pending))
                    if cancel():
                        raise KeyboardInterrupt
                    pub.publish(encode(pending))
                    next_send = time.monotonic() + period
                    deadline = next_send + .325
            time.sleep(.003)
        raise RuntimeError("ROS 已关闭")
    finally:
        try:
            if waiting and not terminal:
                request_stop()
                # Keep the publisher alive while the controller consumes the local stop.
                # A disconnect first would trigger the independent sender-loss fault.
                until = time.monotonic() + 7
                while sent and not ros.is_shutdown() and time.monotonic() < until:
                    if not results:
                        time.sleep(.01)
                        continue
                    response = decode(results.popleft())
                    if (isinstance(response, MotionResult) and response.session_id == session
                            and response.command_sequence in sent):
                        print("停止回执", response.status, response.reason, flush=True)
                        record("result", vars(response))
                        break
                else:
                    if sent:
                        print("未收到停止回执，请按现场停机流程处理。", file=sys.stderr)
        finally:
            for endpoint in endpoints:
                endpoint.unregister()


def execute(actions):
    if not sys.stdin.isatty() or not CHANNEL.is_socket():
        raise RuntimeError("执行需要本机交互终端和已启动的 action-task 控制器")
    import rospy
    from std_msgs.msg import String
    if any(rospy.resolve_name(topic) != topic for topic in (
            ACTION_PREVIEW_TOPIC, ACTION_PREVIEW_RESULT_TOPIC, HARDWARE_RESULT_TOPIC, HARDWARE_STATE_TOPIC)):
        raise RuntimeError("测试禁止重映射控制话题")
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    rospy.init_node("panda_motion_test", anonymous=True, disable_signals=True)
    path = Path(f"motion-test-{time.time_ns()}.jsonl")
    print("日志", path.resolve())
    with path.open("x", encoding="utf-8") as log:
        code = stream(rospy, String, actions, log, lambda: bool(select.select([sys.stdin], [], [], 0)[0]))
    return code, path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--stop", action="store_true", help="立即向本机控制器发送停止请求")
    mode.add_argument("--execute", action="store_true", help="等待独立的本地授权后发送测试动作")
    mode.add_argument("--analyze", type=Path, help="离线统计已有 JSONL 日志")
    parser.add_argument("--speed-test", type=int, choices=tuple(PROFILES), help="Base X 闭环往返步数")
    parser.add_argument("--axis", choices=("x","y","z"), help="Robot Base 轴")
    parser.add_argument("--zero", action="store_true", help="仅两个零平移动作，要求夹爪已闭合")
    args = parser.parse_args(argv)
    try:
        if args.stop:
            request_stop()
            return 0
        if args.analyze is not None:
            analyze(args.analyze)
            return 0
        from panda_deployment.policy import task_control
        control = task_control(LAB_REACH_TASK)
        axis = args.axis or "x"
        if args.speed_test and (args.zero or args.axis):
            parser.error("--speed-test 独立使用，不与 --axis 或 --zero 混用")
        actions = SpeedTest(args.speed_test) if args.speed_test else pattern(axis, args.zero)
        print(f"lab-v3 Reach，{control.policy_hz} Hz，每轴满幅 {control.xyz_scale_m*1000:g} mm，"
              f"Base {axis.upper()}，{len(actions)} 步，理想 {len(actions)/control.policy_hz:g} s，要求夹爪已闭合")
        if args.speed_test:
            print("相对首次实测 TCP 的 Base X 参考 (mm, 步数)", PROFILES[args.speed_test])
            print("每步按实时 TCP 计算动作，Y/Z 纠偏。运动限制由运行中的控制器加载。")
        else:
            print("逐步相对实测位置的请求 (mm)", [0,0] if args.zero else [2,2,2,-2,-2,-2,0,0])
        if not args.execute:
            print("仅预览，未连接设备。正反向请求不保证回到原点。")
            return 0
        code, path = execute(actions)
        if args.speed_test and code == 0:
            analyze(path)
        return code
    except KeyboardInterrupt:
        return 130
    except (ImportError, OSError, RuntimeError, ValueError, KeyError, TypeError) as exc:
        print("操作未完成，请核实现场状态。", exc, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
