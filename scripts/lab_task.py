"""One task selector for lab-v3 policy diagnostics and hardware controller setup."""
import argparse
import json
import os
import pickle
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment.lab_tasks import (
    CLOSED_OFFSET, CONTROL, HOME_TASKS, DYNAMIC_TOOL, start_xyzw, SITE_LIMIT_TASKS, ROOT, TASKS,
    LAB_EE_SPEED_LIMIT_M_S, LAB_EE_SPEED_WARNING_M_S, task_path, check_training, home_tcp, load_task,
)
from panda_deployment.lab_site import check_geometry, episode_settings


def read_contract(cfg, path):
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("训练配置须为 JSON 对象")
    contract = data.get("source_contract", data.get("contract", data))
    return check_training(cfg, contract)


def preview(cfg, path=None, action=None):
    task = cfg["task"]
    closed = cfg["gripper_mode"] == "fixed_closed"
    artifact = Path(cfg["artifact"])
    manifest = artifact / "manifest.json"
    contract = path or (manifest if manifest.exists() else None)
    control = read_contract(cfg, contract) if contract else CONTROL
    info = dict(cfg, control=control, required_start_ee_xyzw=start_xyzw(task), training_home_tcp_base_m=home_tcp(task),
                hardware_tcp_offset_ee_m=CLOSED_OFFSET if closed else None,
                tcp_status="nominal_closed" if closed else "estimated_lab_v3_pad_midpoint",
                missing_files=[] if artifact.is_file() else [n for n in ("manifest.json", "model.npz", "parity.npz")
                               if not (artifact / n).is_file()],
                checked_contract=str(contract) if contract else None,
                integration="lab_v3",
                measured_ee_speed_warning_m_s=LAB_EE_SPEED_WARNING_M_S,
                measured_ee_speed_limit_m_s=LAB_EE_SPEED_LIMIT_M_S,
                execution_disabled=True)
    if not closed:
        info["dynamic_tool"] = DYNAMIC_TOOL
    if action is not None:
        from panda_deployment.action_adapter import lab_action_preview
        info.update(lab_action_preview(task, action))
    return info


def launch_read_only(options):
    return subprocess.call(["roslaunch", "panda_deployment", "panda_hardware_controller.launch",
                            "ros_mode:=state-only", "robotiq_feedback:=true", *options,
                            f"policy_hz:={CONTROL['control_freq']}",
                            "confirm_fci_and_collision_settings:=true"], cwd=ROOT)


def controller_preview(task, episode, limits):
    """Reuse the inference episode geometry. No arm or action-task channel."""
    from panda_deployment.action_adapter import ActionAdapter

    data = episode_settings(task, episode or task_path(task))
    if limits is None:
        from panda_deployment.controller import load_lab_controller
        adapter, builtin = load_lab_controller(task, None)
        check_geometry(task, episode or task_path(task), adapter, builtin)
        options = [f"lab_task:={task}"]
    else:
        options = [f"limits:={limits.resolve(strict=True)}"]
    geometry = {k: data.get(k) for k in ("tcp_offset_ee_m", "pad_offsets_by_width_m")}
    ActionAdapter.lab_task(task, **geometry)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "preview.yaml"
        path.write_text(yaml.safe_dump(dict(lab_preview_task=task, **geometry)))
        return launch_read_only([*options, f"action_preview_config:={path}"])


def main(role, argv):
    parser = argparse.ArgumentParser(allow_abbrev=False, prog="panda_" + role, description="默认仅离线预览，不连接设备")
    select = parser.add_mutually_exclusive_group(required=True)
    select.add_argument("--list", action="store_true")
    select.add_argument("--task", choices=TASKS)
    parser.add_argument("--contract", type=Path, help="离线检查训练 JSON 或导出 manifest")
    parser.add_argument("--action", type=float, nargs=4, help="离线预览归一化动作")
    if role == "policy":
        parser.add_argument("--checkpoint", type=Path, help="Lab-v3 SAC Expert 或 fm-state-replay BC 单文件")
        parser.add_argument("--episode", type=Path)
        parser.add_argument("--live", type=Path)
        parser.add_argument("--output", type=Path)
        parser.add_argument("--experiment", help="实验名称，仅写入日志")
        parser.add_argument("--stage", help="训练阶段，仅写入日志")
        parser.add_argument("--seed", type=int, help="训练随机种子，仅写入日志")
        parser.add_argument("--visualize", action="store_true", help="实时显示目标与观测，仅限实时推理")
        parser.add_argument("--inference-only", action="store_true", help="启动 L515 和 ROS 状态推理，不发动作")
    else:
        readonly = parser.add_mutually_exclusive_group()
        readonly.add_argument("--state-only", action="store_true", help="Reach 内置限位，只发布状态")
        readonly.add_argument("--preview-only", action="store_true", help="只读预览，默认使用内置限位")
        parser.add_argument("--episode", type=Path)
        parser.add_argument("--limits", type=Path)
        parser.add_argument("--when-ready", action="store_true", help="自动初始化后等待新策略并启动一轮")
        parser.add_argument("--auto-init", action="store_true", help="自动准备夹爪和任务 Home，可能立即运动")
        parser.add_argument("--reviewed-home", action="store_true")
        parser.add_argument("--start", action="store_true", help="准备夹爪与任务 Home 后启动 ROS 控制器，默认不授权策略")
        parser.add_argument("--confirm-fci-and-collision-settings", action="store_true")
    args = parser.parse_args(argv)
    if role == "controller" and args.when_ready and not args.auto_init:
        parser.error("--when-ready requires --auto-init")
    if role == "controller" and (args.start or args.reviewed_home or args.auto_init):
        if not (args.start and args.reviewed_home and args.task in HOME_TASKS and sys.stdin.isatty()):
            parser.error("Reviewed Lab startup requires an explicit task and a local terminal")
    checkpoint = getattr(args, "checkpoint", None)
    if checkpoint and (args.list or args.contract or args.action):
        parser.error("--checkpoint 仅与 --task 和可选的 --inference-only 一起使用")
    live = args.inference_only if role == "policy" else args.start
    if role == "policy" and not (live and args.task) and (args.visualize or any(
            x is not None for x in (args.episode, args.live, args.output, args.experiment, args.stage, args.seed))):
        parser.error("回合、相机、输出和实验参数仅用于实时推理")
    if role == "controller" and live and (args.limits or args.episode):
        parser.error("Lab-v3 实机执行统一使用内置参数")
    if role == "controller" and args.state_only:
        if (args.task != "reach" or not args.confirm_fci_and_collision_settings
                or args.start or args.action or args.contract or args.limits or args.episode):
            parser.error("只读状态需要 --task reach --state-only --confirm-fci-and-collision-settings")
        return launch_read_only(["lab_task:=reach"])
    if role == "controller" and args.limits and not args.preview_only and (args.task not in SITE_LIMIT_TASKS or args.action or args.contract):
        parser.error("执行限位文件仅适用于物体任务")
    if role == "controller" and args.episode and not (args.preview_only or args.limits):
        parser.error("执行配置核对需要 --limits")
    if role == "controller" and args.preview_only:
        builtin = args.limits is None
        if not (args.task and args.confirm_fci_and_collision_settings and (builtin or (args.episode and args.limits))
                and not (args.start or args.action or args.contract)):
            parser.error("预览需要 --task --preview-only --confirm-fci-and-collision-settings，现场限位需同时提供 --episode --limits")
        try:
            return controller_preview(args.task, args.episode, args.limits)
        except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as exc:
            parser.error(str(exc))
    if role == "controller" and args.start != args.confirm_fci_and_collision_settings:
        parser.error("--start 和 --confirm-fci-and-collision-settings 必须同时提供")
    if (args.list and (live or args.action or args.contract)) or (live and (args.contract or args.action)):
        parser.error("列表、离线检查和启动选项不可混用")
    try:
        if args.list:
            for task in TASKS:
                cfg = load_task(task)
                print(task, cfg["gripper_mode"], "Lab 实机入口" if task in HOME_TASKS else "仅离线检查")
            return 0
        cfg = load_task(args.task)
        if checkpoint:
            cfg["artifact"] = str(checkpoint.expanduser().resolve(strict=True))
            if not Path(cfg["artifact"]).is_file():
                raise ValueError("--checkpoint 需要单个权重文件")
        single_file = Path(cfg["artifact"]).is_file()
        if role == "policy" and Path(cfg["artifact"]).suffix == ".pt" and not single_file:
            raise ValueError(f"Missing policy for {args.task}: {cfg['artifact']}")
        if not live and single_file and role == "policy" and not args.contract and not args.action:
            from panda_deployment.lab_policy import check_checkpoint
            metadata = check_checkpoint(args.task, Path(cfg["artifact"]))
            print(json.dumps(dict(**metadata, checkpoint=cfg["artifact"],
                                  execution_disabled=True, inference_check="passed"), indent=2))
            return 0
        if role == "controller" and args.limits:
            from panda_deployment.controller import load_lab_controller
            adapter, limits = load_lab_controller(args.task, args.limits)
            if args.episode:
                check_geometry(args.task, args.episode, adapter, limits)
            if not live:
                print(json.dumps(dict(task=args.task, policy_task=adapter.policy_task,
                                      required_start_ee_xyzw=start_xyzw(args.task),
                                      tcp_offset_ee_m=limits.tcp_offset_ee_m, tcp_workspace=limits.tcp_workspace,
                                      pad_calibration_id=adapter.pads.calibration_id if adapter.pads else None,
                                      robotiq_caps=limits.robotiq_caps,
                                      execution_disabled=True, site_check="passed"), indent=2))
                return 0
        if not live:
            print(json.dumps(preview(cfg, args.contract, args.action), indent=2, allow_nan=False))
            return 0
        if role == "controller":
            options = []
            if args.task in SITE_LIMIT_TASKS:
                from panda_deployment.controller import load_lab_controller
                load_lab_controller(args.task, None)
                options = [f"lab_task:={args.task}"]
            auto = ["--auto-init"] if args.auto_init else []
            if auto:
                if os.tcgetpgrp(0) != os.getpgrp() or not os.environ.get("PANDA_ROBOT_ADDRESS"):
                    parser.error("Automatic initialization needs a foreground Opti terminal and PANDA_ROBOT_ADDRESS")
                if args.when_ready:
                    from panda_deployment.robot_state import XYZ_SOCKET
                    if XYZ_SOCKET.exists():
                        parser.error("Existing controller socket. Check the previous controller before startup.")
                    print("LIVE: initialization followed by one automatic policy start on READY.", flush=True)
                result = subprocess.call([sys.executable, "-I", "-B", "scripts/controller_state_test.py",
                                          args.task, "--read", os.environ["PANDA_ROBOT_ADDRESS"]], cwd=ROOT)
                if result:
                    return result
                print(f"LIVE {args.task}: automatic gripper activation, endpoint and Home preparation enabled.", flush=True)
            # Reject missing or unpatched SDKs before any gripper preparation.
            for command in (
                ["scripts/panda_cartesian_home.py", "--task", args.task, "--check-sdk"],
                ["scripts/panda_gripper_init.py", "--prepare-task", args.task, *auto],
                ["scripts/panda_cartesian_home.py", "--task", args.task, "--prepare-controller", "--reviewed-home",
                 "--confirm-fci-and-collision-settings", *auto],
            ):
                result = subprocess.call([sys.executable, "-B", *command], cwd=ROOT)
                if result:
                    return result
            launch = ["roslaunch", "panda_deployment", "panda_hardware_controller.launch",
                      "ros_mode:=action-task", f"reviewed_home:={args.task}", *options,
                      f"policy_hz:={CONTROL['control_freq']}", "confirm_fci_and_collision_settings:=true"]
            if args.when_ready:
                if __package__:
                    from .reach_session import launch_when_ready
                else:
                    from reach_session import launch_when_ready
                return launch_when_ready(launch, args.task)
            return subprocess.call(launch, cwd=ROOT)
        if not single_file and not (args.task == "reach" and (Path(cfg["artifact"]) / "manifest.json").is_file()):
            raise ValueError("需要 --checkpoint 或已配置的策略文件")
        local = ROOT / "configs/local"
        camera = args.live or local / "camera.yaml"
        episode = args.episode or task_path(args.task)
        output = args.output or ROOT / "outputs" / (args.task + "-" + str(time.time_ns()))
        if __package__:
            from .lab_perception import run_perception
        else:
            from lab_perception import run_perception
        return run_perception(args.task, checkpoint=Path(cfg["artifact"]), task_stream=True,
                              live=camera, episode=episode, output=output,
                              experiment=args.experiment, stage=args.stage, seed=args.seed, visualize=args.visualize)
    except (ValueError, KeyError, TypeError, OSError, RuntimeError, EOFError, pickle.UnpicklingError, yaml.YAMLError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2:]))
