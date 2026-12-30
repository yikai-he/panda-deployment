#!/usr/bin/env python3
"""OptiPlex 六方向分段往返。默认预览，每轮由操作者单独授权。"""
import argparse
import csv
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
if not (ROOT / "maintenance/panda_workspace_test.py").is_file():
    ROOT = Path.cwd()
sys.path.insert(0, str(ROOT))
from maintenance.panda_workspace_test import Probe, HALF

STAGES = {
    "front": (10, 50, 100, 150, 200, 250, 280),
    "back": (10, 50, 100, 150, 180),
    "left": (10, 50, 100, 150, 180),
    "right": (10, 50, 100, 150, 180),
    "up": (10, 50, 100, 150, 200, 250, 280),
    "down": (10, 20, 30, 40),
}
FIELDS = ("face", "distance_mm", "status", "target_hits", "home_error_mm",
          "sampled_min_margin_mm", "peak_ee_mm_s", "tracking_max_mm", "log")


def plan(start, *, max_only=False):
    if max_only:
        if start:
            raise ValueError("六方向模式不支持跳过方向")
        return [(face, distances[-1]) for face, distances in STAGES.items()]
    steps = [(face, mm) for face, distances in STAGES.items() for mm in distances]
    if start:
        face, mm = start.split(":")
        steps = steps[steps.index((face, int(mm))):]
    return steps


def verify(folder, face, mm):
    path, = folder.glob("motion-test-*.jsonl")
    count, speeds, errors = 0, [], []
    result = last = None
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            event, data = row["event"], row["data"]
            if event == "request":
                count += 1
            if event == "receipt":
                if data.get("accepted") is not True:
                    raise ValueError("发现拒绝回执")
                errors.append(data["measured_to_commanded_ee_m"] * 1000)
            if event == "state" and count and data.get("cartesian_velocity_base"):
                speeds.append(1000 * math.hypot(*data["cartesian_velocity_base"][:3]))
            if event == "result":
                result = data
            last = row
    if (count != 200 or len(errors) != count or not speeds or not result
            or result["status"] != "stopped" or result["reason"] != "task_step_limit"
            or last["event"] != "probe_complete"):
        raise ValueError("缺少完整的 200 步往返、结束回执或回程确认")
    summary = last["data"]
    if (summary["face"] != face or summary["target_tcp_base_m"] != Probe(face, mm).point(HALF-1)
            or not 3 <= summary["target_hits"] <= 10 or not 0 <= summary["home_error_mm"] <= 1
            or not summary["sampled_min_margin_mm"] >= 15):
        raise ValueError("测试目标或回程结果不匹配")
    return [summary["target_hits"], summary["home_error_mm"], summary["sampled_min_margin_mm"],
            max(speeds), max(errors), str(path)]


def run_one(folder, face, mm):
    # Keep the child alive while it requests and checks a controlled stop.
    child = subprocess.Popen([sys.executable, "-B", str(ROOT / "maintenance/panda_workspace_test.py"),
                              face, "--distance-mm", str(mm), "--execute"], cwd=folder)
    try:
        return child.wait()
    except KeyboardInterrupt:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            child.wait()
        raise


def run(steps, output, *, max_only=False):
    output.mkdir(parents=True, exist_ok=False)
    print("结果目录", output, flush=True)
    with (output / "summary.csv").open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(FIELDS)
        for i, (face, mm) in enumerate(steps, 1):
            tag = f"{face}:{mm}"
            print(f"\n[{i}/{len(steps)}] {face} {mm} mm 往返。确认 Home、工具、往返净空、制动余量及急停。")
            if not max_only and input(f"输入 {tag} 准备本轮，其他输入退出 > ").strip() != tag:
                print("已退出，未启动本轮。")
                return 1
            folder = output / f"{i:02d}-{face}-{mm}"
            folder.mkdir()
            print("仅在子脚本显示等待授权后，才可在另一终端单次授权 200 步。", flush=True)
            try:
                code = run_one(folder, face, mm)
                if code:
                    raise RuntimeError(f"子脚本退出码 {code}，请核实停稳与控制器状态")
                metrics = verify(folder, face, mm)
            except (Exception, KeyboardInterrupt):
                writer.writerow([face, mm, "incomplete", "", "", "", "", "", str(folder)])
                raise
            writer.writerow([face, mm, "passed", *metrics])
            stream.flush()
            print(f"通过 {tag}，Home 误差 {metrics[1]:.3f} mm，采样峰值 {metrics[3]:.3f} mm/s")
    print("所选行程全部通过，仅覆盖本次轴向路径。")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--max-only", action="store_true",
                           help="只测试每个方向的最大预设行程，单次启动共六轮，仍需逐轮本地授权")
    selection.add_argument("--start", help="从指定行程开始，例如 front:100，之前行程不计入本次结果")
    parser.add_argument("--execute", action="store_true", help="逐轮启动本机测试，每轮另需授权")
    args = parser.parse_args(argv)
    try:
        steps = plan(args.start, max_only=args.max_only)
    except ValueError:
        parser.error("--start 必须是预览中的方向和距离，例如 front:100")
    if args.max_only:
        print("六方向最大预设行程，跳过分段测试，距边界 20 mm。每次回到 Home 后等待下一轮本地授权。")
    print("Robot Base 闭合指垫中心 TCP 目标 (mm)，每轮 200 步，要求夹爪已闭合，返回 Home")
    for face, mm in steps:
        probe = Probe(face, mm)
        print(f"{face}:{mm}", [round(x*1000, 4) for x in probe.point(HALF-1)])
    print(f"共 {len(steps)} 轮，每轮理想 25 秒。未验证整臂可达性或净空。")
    if not args.execute:
        print("仅预览，不连接设备。")
        return 0
    if not sys.stdin.isatty():
        parser.error("执行需要本机交互终端")
    try:
        return run(steps, ROOT / "results" / f"workspace-{time.time_ns()}", max_only=args.max_only)
    except (KeyboardInterrupt, EOFError):
        print("测试中断。请核实现场停稳状态。", file=sys.stderr)
        return 130
    except Exception as exc:
        print("停止后续测试。", exc, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
