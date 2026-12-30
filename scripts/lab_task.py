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
        raise ValueError("Training configuration must be a JSON object")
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
        info["dynamic_tool"] = DYNAMIC_TOOL.copy()
        for key, value in cfg.get("gripper", {}).items():
            info["dynamic_tool"]["robotiq_" + key] = value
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

    path = episode or task_path(task)
    if limits is None:
        from panda_deployment.controller import load_lab_controller
        adapter, builtin = load_lab_controller(task, None)
        data = check_geometry(task, path, adapter, builtin)
        options = [f"lab_task:={task}"]
    else:
        data = episode_settings(task, path)
        options = [f"limits:={limits.resolve(strict=True)}"]
    geometry = {k: data.get(k) for k in ("tcp_offset_ee_m", "pad_offsets_by_width_m")}
    ActionAdapter.lab_task(task, **geometry)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "preview.yaml"
        path.write_text(yaml.safe_dump(dict(lab_preview_task=task, **geometry)))
        return launch_read_only([*options, f"action_preview_config:={path}"])


def start_controller(args, parser):
    options = []
    if args.task in SITE_LIMIT_TASKS:
        from panda_deployment.controller import load_lab_controller
        load_lab_controller(args.task, None)
        options = [f"lab_task:={args.task}"]
    if os.tcgetpgrp(0) != os.getpgrp() or not os.environ.get("PANDA_ROBOT_ADDRESS"):
        parser.error("Automatic initialization needs a foreground Opti terminal and PANDA_ROBOT_ADDRESS")
    from panda_deployment.robot_state import XYZ_SOCKET
    if XYZ_SOCKET.exists():
        parser.error("Existing controller socket. Check the previous controller before startup.")
    print(f"LIVE {args.task}: automatic gripper activation, endpoint and Home preparation enabled. "
          "Motion may begin without prompts. Software stop is unavailable during preparation.", flush=True)
    if args.preview_ready:
        print("READY PREVIEW: initialization may move. No policy authorization will be sent.", flush=True)
    else:
        print("LIVE: the first new matching policy will start one episode on READY. No run command needed.", flush=True)
    result = subprocess.call([sys.executable, "-I", "-B", "scripts/controller_state_test.py",
                              args.task, "--read", os.environ["PANDA_ROBOT_ADDRESS"]], cwd=ROOT)
    if result:
        return result
    # Reject missing or unpatched SDKs before any gripper preparation.
    for command in (
        ["scripts/panda_cartesian_home.py", "--task", args.task, "--check-sdk"],
        ["scripts/panda_gripper_init.py", "--prepare-task", args.task, "--auto-init"],
        ["scripts/panda_cartesian_home.py", "--task", args.task, "--prepare-controller", "--reviewed-home",
         "--confirm-fci-and-collision-settings", "--auto-init"],
    ):
        result = subprocess.call([sys.executable, "-B", *command], cwd=ROOT)
        if result:
            return result
    launch = ["roslaunch", "panda_deployment", "panda_hardware_controller.launch",
              "ros_mode:=action-task", f"reviewed_home:={args.task}", *options,
              f"policy_hz:={CONTROL['control_freq']}", "confirm_fci_and_collision_settings:=true"]
    if __package__:
        from .lab_session import launch_when_ready
    else:
        from lab_session import launch_when_ready
    return launch_when_ready(launch, args.task, preview=args.preview_ready)


def list_tasks():
    for task in TASKS:
        cfg = load_task(task)
        print(task, cfg["gripper_mode"], "Lab hardware" if task in HOME_TASKS else "Offline only")
    return 0


def report(data):
    print(json.dumps(data, indent=2, allow_nan=False))
    return 0


def controller_command(args, parser):
    if args.start or args.reviewed_home or args.auto_init or args.when_ready or args.preview_ready:
        if not (args.start and args.reviewed_home and args.task in HOME_TASKS and sys.stdin.isatty()):
            parser.error("Reviewed Lab startup requires an explicit task and a local terminal")

    hardware = args.start or args.state_only or args.preview_only
    if hardware != args.confirm_fci_and_collision_settings:
        parser.error("Hardware access requires an explicit mode and --confirm-fci-and-collision-settings")
    if hardware and (args.list or args.action or args.contract):
        parser.error("Cannot combine hardware access and offline checks")
    if args.state_only:
        if args.task != "reach" or args.episode or args.limits:
            parser.error("State-only mode requires built-in Reach limits")
        return launch_read_only(["lab_task:=reach"])
    if args.preview_only:
        if args.limits and not args.episode:
            parser.error("Site preview requires both --episode and --limits")
        return controller_preview(args.task, args.episode, args.limits)
    if args.start:
        if args.limits or args.episode:
            parser.error("Lab-v3 hardware execution requires built-in settings")
        load_task(args.task)
        return start_controller(args, parser)
    if args.episode and not args.limits:
        parser.error("Configuration checks require --limits")
    if args.limits:
        if args.task not in SITE_LIMIT_TASKS or args.action or args.contract:
            parser.error("Site limits apply only to object tasks without diagnostic options")
        from panda_deployment.controller import load_lab_controller
        load_task(args.task)
        adapter, limits = load_lab_controller(args.task, args.limits)
        if args.episode:
            check_geometry(args.task, args.episode, adapter, limits)
        return report(dict(
            task=args.task, policy_task=adapter.policy_task, required_start_ee_xyzw=start_xyzw(args.task),
            tcp_offset_ee_m=limits.tcp_offset_ee_m, tcp_workspace=limits.tcp_workspace,
            pad_calibration_id=adapter.pads.calibration_id if adapter.pads else None,
            robotiq_caps=limits.robotiq_caps, execution_disabled=True, site_check="passed",
        ))
    if args.list:
        return list_tasks()
    return report(preview(load_task(args.task), args.contract, args.action))


def policy_command(args, parser):
    diagnostics = args.contract or args.action
    if (args.checkpoint or args.inference_only) and (args.list or diagnostics):
        parser.error("列表、离线预览与权重或实时推理选项不可混用")
    if not args.inference_only and (args.visualize or any(
            x is not None for x in (args.episode, args.live, args.output, args.experiment, args.stage, args.seed))):
        parser.error("回合、相机、输出和实验参数仅用于实时推理")
    if args.list:
        return list_tasks()
    cfg = load_task(args.task, checkpoint=args.checkpoint)
    artifact = Path(cfg["artifact"])
    single_file = artifact.is_file()
    if artifact.suffix == ".pt" and not single_file:
        raise ValueError(f"Missing policy for {args.task}: {artifact}")
    if not args.inference_only:
        if diagnostics or not single_file:
            return report(preview(cfg, args.contract, args.action))
        from panda_deployment.lab_policy import check_checkpoint
        return report(dict(**check_checkpoint(args.task, artifact, task_config=cfg), checkpoint=str(artifact),
                           execution_disabled=True, inference_check="passed"))
    if not single_file:
        raise ValueError("需要 --checkpoint 或已配置的策略文件")
    if __package__:
        from .lab_perception import run_perception
    else:
        from lab_perception import run_perception
    return run_perception(args.task, task_config=cfg, checkpoint=artifact, task_stream=True,
                          live=args.live or ROOT / "configs/local/camera.yaml",
                          episode=args.episode or task_path(args.task),
                          output=args.output or ROOT / "outputs" / f"{args.task}-{time.time_ns()}",
                          experiment=args.experiment, stage=args.stage, seed=args.seed, visualize=args.visualize)


def main(role, argv):
    parser = argparse.ArgumentParser(allow_abbrev=False, prog="panda_" + role, description="Offline preview by default. No device connection.")
    if role not in ("controller", "policy"):
        parser.error("Expected controller or policy")
    select = parser.add_mutually_exclusive_group(required=True)
    select.add_argument("--list", action="store_true")
    select.add_argument("--task", choices=TASKS)
    parser.add_argument("--contract", type=Path, help="Check training JSON or an exported manifest offline")
    parser.add_argument("--action", type=float, nargs=4, help="Preview a normalized action offline")
    parser.add_argument("--episode", type=Path)
    if role == "policy":
        parser.add_argument("--checkpoint", type=Path, help="Lab-v3 SAC Expert 或 fm-state-replay BC 单文件")
        parser.add_argument("--live", type=Path)
        parser.add_argument("--output", type=Path)
        parser.add_argument("--experiment", help="实验名称，仅写入日志")
        parser.add_argument("--stage", help="训练阶段，仅写入日志")
        parser.add_argument("--seed", type=int, help="训练随机种子，仅写入日志")
        parser.add_argument("--visualize", action="store_true", help="实时显示目标与观测，仅限实时推理")
        parser.add_argument("--inference-only", action="store_true", help="启动 L515 和 ROS 状态推理，不发动作")
    else:
        modes = parser.add_mutually_exclusive_group()
        modes.add_argument("--state-only", action="store_true", help="Publish state only using built-in Reach limits")
        modes.add_argument("--preview-only", action="store_true", help="Read-only preview using built-in limits by default")
        parser.add_argument("--limits", type=Path)
        startup = parser.add_mutually_exclusive_group()
        startup.add_argument("--when-ready", action="store_true", help="Compatibility flag for the default automatic single start")
        startup.add_argument("--preview-ready", action="store_true", help="Check READY without granting policy motion. Initialization may move.")
        parser.add_argument("--auto-init", action="store_true", help="Compatibility flag. Reviewed startup always initializes automatically.")
        parser.add_argument("--reviewed-home", action="store_true")
        modes.add_argument("--start", action="store_true", help="Automatically prepare the gripper and Home without prompts before ROS startup. May move immediately. The first new policy starts on READY unless --preview-ready is set.")
        parser.add_argument("--confirm-fci-and-collision-settings", action="store_true")
    args = parser.parse_args(argv)
    if args.list and (args.action or args.contract):
        parser.error("Cannot combine task listing and offline checks")
    try:
        command = policy_command if role == "policy" else controller_command
        return command(args, parser)
    except (ValueError, KeyError, TypeError, OSError, RuntimeError, EOFError, pickle.UnpicklingError, yaml.YAMLError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2:]))
