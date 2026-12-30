"""Prepare and check Lab-v3 files offline. Does not source lab.env or open devices."""
import argparse
import json
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from panda_deployment.lab_tasks import CLOSED_OFFSET, DYNAMIC_TASKS, TASKS, load_task, task_path, session_grip
from panda_deployment.lab_site import episode_defaults, site_environment, read, check_geometry, validate_camera

CONFIG = ROOT / "configs"
LOCAL = CONFIG / "local"


def initialize(local, serial=None, ipc=None, sdk=None, *, with_examples=False):
    camera = read(CONFIG / "realsense_l515.yaml")
    camera["live"]["camera"].update(serial=serial, sdk_package_dir=sdk)
    files = {"camera.yaml": camera}
    for key in ("calibration", "nail_axis", "lab_measurements", "foundationpose"):
        files[key + ".yaml"] = read(CONFIG / (key + ".example.yaml"))
    # --ipc historically configured the replay templates, never lab.env.
    if with_examples or ipc:
        files.update(episode_examples(ipc))
    created = []
    for name, value in files.items():
        path = local / name
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        try:
            with path.open("x", encoding="utf-8") as out:
                yaml.safe_dump(value, out, sort_keys=False)
        except FileExistsError:
            continue
        created.append(name)
    return created


def episode_examples(ipc):
    files = {}
    for task in TASKS:
        episode = episode_defaults(task)
        if ipc:
            episode["ipc_directory"] = ipc
        files[f"episodes/{task}.yaml"] = episode
        if task == "reach":
            continue
        template = "lab_hammer_limits" if task in DYNAMIC_TASKS else "lab_object_limits"
        limits = read(CONFIG / (template + ".example.json"))
        if task in DYNAMIC_TASKS:
            episode["pad_offsets_by_width_m"] = limits["pad_offsets_by_width_m"]
        else:
            episode["tcp_offset_ee_m"] = CLOSED_OFFSET if task == "button" else limits["tcp_offset_ee_m"]
    return files


def check_calibration(local):
    from panda_deployment.perception.task_observation import TaskObservationBuilder
    data = read(local / "calibration.yaml")
    if data["camera_frame"] != "l515_color_optical_frame":
        raise ValueError("Expected L515 color optical extrinsic")
    TaskObservationBuilder("reach", data, [0.,0.,0.])


def check_episode(local, task):
    from panda_deployment.lab_episode import Decisions
    Decisions(task, task_path(task), local / "calibration.yaml",
              None, task_stream=True)


def check_controller(task, compare):
    from panda_deployment.controller import load_lab_controller
    adapter, limits = load_lab_controller(task, None)
    if compare:
        check_geometry(task, task_path(task), adapter, limits)


def check_policy(task, checkpoint):
    from panda_deployment.lab_policy import check_checkpoint
    cfg = load_task(task, checkpoint=checkpoint)
    return check_checkpoint(task, Path(cfg["artifact"]), task_config=cfg)


def inspect(tasks=TASKS, role="both", checkpoint=None, skip_policy=False):
    report = {}
    def check(key, fn, *args):
        try:
            fn(*args)
        except Exception as exc:
            report[key] = str(exc) or type(exc).__name__
        else:
            report[key] = "OK"

    if role != "controller":
        from panda_deployment.perception.lab_pipeline import resources, foundationpose_runtime
        def assets(task):
            _, targets = resources(task, CONFIG / "lab_perception.yaml")
            for _, path, _ in targets.values():
                if not path.is_file():
                    raise FileNotFoundError(path)

        check("lab.env", site_environment, LOCAL)
        check("camera", lambda: validate_camera(read(LOCAL / "camera.yaml")["live"]["camera"]))
        check("extrinsic", check_calibration, LOCAL)
        check("FoundationPose", lambda: foundationpose_runtime(read(CONFIG / "lab_perception.yaml")))
    for task in tasks:
        if task in DYNAMIC_TASKS or task == "button":
            check(task + ".gripper", session_grip, task)
        if role != "controller":
            check(task + ".assets", assets, task)
            check(task + ".episode", check_episode, LOCAL, task)
            if not skip_policy:
                check(task + ".policy", check_policy, task, checkpoint)
        if role != "gpu":
            check(task + ".limits", check_controller, task, role == "both")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    init = modes.add_parser("init", help="Create only missing local templates")
    init.add_argument("--serial")
    init.add_argument("--with-examples", action="store_true", help="Also generate offline episode templates")
    init.add_argument("--ipc", help="IPC directory for offline templates (implies --with-examples)")
    init.add_argument("--sdk")
    check = modes.add_parser("check", help="Static checks only. Any failure exits with code 1.")
    check.add_argument("--role", choices=["controller","gpu","both"], default="both")
    check.add_argument("--task", choices=TASKS)
    policy = check.add_mutually_exclusive_group()
    policy.add_argument("--checkpoint", type=Path)
    policy.add_argument("--skip-policy", action="store_true", help="Check site configuration only")
    args = parser.parse_args()
    if args.mode == "init":
        for name in initialize(LOCAL, args.serial, args.ipc, args.sdk, with_examples=args.with_examples):
            print("Created", LOCAL / name)
        return 0
    if args.checkpoint and (not args.task or args.role == "controller"):
        parser.error("--checkpoint requires --task on the inference host")
    report = inspect([args.task] if args.task else TASKS, args.role, args.checkpoint, args.skip_policy)
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return int(any(v != "OK" for v in report.values()))


if __name__ == "__main__":
    sys.exit(main())
