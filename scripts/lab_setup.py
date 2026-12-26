"""Prepare and check Lab-v3 files offline. Does not source lab.env or open devices."""
import argparse
import json
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from panda_deployment.lab_tasks import DYNAMIC_TASKS, TASKS, SITE_LIMIT_TASKS, load_task
from panda_deployment.lab_site import site_environment, read, check_geometry, validate_camera

CONFIG = ROOT / "configs"
LOCAL = CONFIG / "local"


def initialize(local, serial=None, ipc=None, sdk=None):
    camera = read(CONFIG / "realsense_l515.yaml")
    camera["live"]["camera"].update(serial=serial, sdk_package_dir=sdk)
    files = {"camera.yaml": camera, "tasks/reach.yaml": dict(goal_world_m=[None]*3)}
    for key in ("calibration", "nail_axis", "lab_measurements", "foundationpose"):
        files[key + ".yaml"] = read(CONFIG / (key + ".example.yaml"))
    for task in TASKS:
        episode = dict(task=task, success_frames=3)
        if ipc:
            episode["ipc_directory"] = ipc
        files[f"episodes/{task}.yaml"] = episode
        if task == "reach":
            continue
        template = "lab_hammer_limits" if task in DYNAMIC_TASKS else "lab_object_limits"
        limits = read(CONFIG / (template + ".example.json"))
        limits["lab_task"] = task
        episode.update(goal_world_m="auto", T_cad_task_object={})
        if task.startswith("window_"):
            episode.update(closed_marker_base_m=None, opening_axis_base=None)
        if task in DYNAMIC_TASKS:
            episode["pad_offsets_by_width_m"] = limits["pad_offsets_by_width_m"]
        else:
            episode["tcp_offset_ee_m"] = limits["tcp_offset_ee_m"]
        files[f"{task}.limits.json"] = limits
    created = []
    for name, value in files.items():
        path = local / name
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        try:
            with path.open("x", encoding="utf-8") as out:
                if path.suffix == ".json":
                    out.write(json.dumps(value, indent=2) + "\n")
                else:
                    yaml.safe_dump(value, out, sort_keys=False)
        except FileExistsError:
            continue
        created.append(name)
    return created


def check_calibration(local):
    from panda_deployment.perception.task_observation import TaskObservationBuilder
    data = read(local / "calibration.yaml")
    if data["camera_frame"] != "l515_color_optical_frame":
        raise ValueError("Expected L515 color optical extrinsic")
    TaskObservationBuilder("reach", data, [0.,0.,0.])


def check_episode(local, task):
    from panda_deployment.lab_episode import Decisions
    from panda_deployment.perception.nail_axis import NailAxis
    axis = NailAxis.load(local / "nail_axis.yaml") if task == "hammer" else None
    Decisions(task, local / "episodes" / (task + ".yaml"), local / "calibration.yaml",
              None, nail=axis, task_stream=True)


def check_controller(local, task, compare):
    from panda_deployment.controller import load_lab_controller
    adapter, limits = load_lab_controller(task, None if task == "reach" else local / (task + ".limits.json"))
    if compare:
        check_geometry(task, local / "episodes" / (task + ".yaml"), adapter, limits)


def check_policy(task, cfg, checkpoint):
    from panda_deployment.lab_policy import check_checkpoint
    return check_checkpoint(task, checkpoint or Path(cfg["artifact"]))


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
        from panda_deployment.perception.lab_pipeline import resources, foundationpose_runtime, nail_axis
        def assets(task):
            _, targets = resources(task, CONFIG / "lab_perception.yaml")
            for _, path, _ in targets.values():
                if not path.is_file():
                    raise FileNotFoundError(path)

        check("lab.env", site_environment, LOCAL)
        check("camera", lambda: validate_camera(read(LOCAL / "camera.yaml")["live"]["camera"]))
        check("extrinsic", check_calibration, LOCAL)
        check("FoundationPose", lambda: foundationpose_runtime(read(CONFIG / "lab_perception.yaml")))
        if "hammer" in tasks:
            check("nail_axis", lambda: nail_axis(read(CONFIG / "lab_perception.yaml")))
    for task in tasks:
        if role != "controller":
            check(task + ".assets", assets, task)
            check(task + ".episode", lambda: check_episode(LOCAL, task))
            if not skip_policy:
                check(task + ".policy", lambda: check_policy(task, load_task(task), checkpoint))
        if role != "gpu":
            check(task + ".limits", check_controller, LOCAL, task, role == "both")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    init = modes.add_parser("init", help="Create only missing local templates")
    init.add_argument("--serial")
    init.add_argument("--ipc")
    init.add_argument("--sdk")
    check = modes.add_parser("check", help="Static checks only. Any failure exits with code 1.")
    check.add_argument("--role", choices=["controller","gpu","both"], default="both")
    check.add_argument("--task", choices=TASKS)
    policy = check.add_mutually_exclusive_group()
    policy.add_argument("--checkpoint", type=Path)
    policy.add_argument("--skip-policy", action="store_true", help="Check site configuration only")
    args = parser.parse_args()
    if args.mode == "init":
        for name in initialize(LOCAL, args.serial, args.ipc, args.sdk):
            print("Created", LOCAL / name)
        return 0
    if args.checkpoint and (not args.task or args.role == "controller"):
        parser.error("--checkpoint requires --task on the inference host")
    report = inspect([args.task] if args.task else TASKS, args.role, args.checkpoint, args.skip_policy)
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return int(any(v != "OK" for v in report.values()))


if __name__ == "__main__":
    sys.exit(main())
