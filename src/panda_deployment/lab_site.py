"""Site inputs shared by preflight, inference and controller checks."""
from pathlib import Path
import shlex
from string import Template

import yaml

from .control_protocol import HARDWARE_STATE_TOPIC, finite_vector
from .lab_tasks import CLOSED_OFFSET, DYNAMIC_TASKS, load_task, task_path


def read(path):
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def site_environment(local):
    """Read only simple assignments used by the launchers. Never run shell code."""
    values = {}
    keys = {"LAB_ROOT", "DEPLOY_DIR", "ROS_STATE_DIR", "ROS_STATE_TOPIC"}
    for line in (local / "lab.env").read_text().splitlines():
        key, _, raw = line.strip().partition("=")
        if key in keys:
            parts = shlex.split(raw, comments=True)
            if len(parts) != 1 or any(c in raw for c in ("`", "$(")):
                raise ValueError(f"Expected a simple assignment for {key}")
            values[key] = Template(parts[0]).substitute(values)
    if values.get("ROS_STATE_TOPIC") != HARDWARE_STATE_TOPIC or not Path(values.get("ROS_STATE_DIR", "")).is_absolute():
        raise ValueError("Check ROS_STATE_TOPIC and ROS_STATE_DIR in lab.env")
    return values


def episode_settings(task, path, *, task_stream=False):
    if path == task_path(task):
        from .lab_tasks import DYNAMIC_TOOL, WINDOW_FIXTURE
        data = dict(task=task, success_frames=3)
        if task != "reach":
            data.update(goal_world_m="auto", T_cad_task_object={})
        if task == "window_close":
            data.update(goal_mode="capture", window_handle_offset_z_m=-.040)
        elif task.startswith("window_"):
            if not WINDOW_FIXTURE:
                raise ValueError("Missing built-in window closed marker and opening axis")
            data.update(WINDOW_FIXTURE)
        if task in DYNAMIC_TASKS:
            if not DYNAMIC_TOOL:
                raise ValueError("Missing built-in Robotiq pad calibration")
            data["pad_offsets_by_width_m"] = DYNAMIC_TOOL["pad_offsets_by_width_m"]
        else:
            data["tcp_offset_ee_m"] = CLOSED_OFFSET
    else:
        data = read(path)
    if data["task"] != task:
        raise ValueError("Episode task mismatch")
    if task == "reach":
        cfg = load_task(task)
        # The default lab datum is the base mounting plane. Explicit custom
        # episodes may still supply a different table height or a fixed goal.
        if "goal_world_m" not in data and cfg["goal_world_m"] == "auto" and "goal_mode" not in data:
            data.setdefault("table_z_base_m", 0.0)
            data.setdefault("reach_height_m", .15)
        data.setdefault("goal_world_m", cfg["goal_world_m"])
        data.setdefault("T_cad_task_object", {"cube": cfg["T_cad_task_object"]})
        data.setdefault("tcp_offset_ee_m", CLOSED_OFFSET)
        if task_stream:
            if (not data.get("setup_from") and data.get("goal_mode") != "auto"
                    and data["goal_world_m"] != "auto"):
                finite_vector(data["goal_world_m"], 3, "Reach goal_world_m")
            if tuple(data["tcp_offset_ee_m"]) != CLOSED_OFFSET or data.get("stabilize_yaw"):
                raise ValueError("Reach requires the closed-pad TCP and built-in upright cube handling (omit stabilize_yaw)")
    return data


def ipc_directory(data, episode, local):
    configured = data.get("ipc_directory")
    if not (local / "lab.env").exists():
        return configured
    expected = Path(site_environment(local)["ROS_STATE_DIR"]).resolve()
    if configured and (episode.parent / Path(configured).expanduser()).resolve() != expected:
        raise ValueError("Episode ipc_directory differs from ROS_STATE_DIR")
    return str(expected)


def check_geometry(task, path, adapter, limits):
    data = episode_settings(task, path)
    if adapter.pads:
        from .action_adapter import PadCalibration
        if (data.get("tcp_offset_ee_m") is not None or
                PadCalibration(data["pad_offsets_by_width_m"]).calibration_id != adapter.pads.calibration_id):
            raise ValueError("Controller and episode pad tables differ")
    elif finite_vector(data["tcp_offset_ee_m"], 3, "tcp_offset_ee_m") != limits.tcp_offset_ee_m:
        raise ValueError("Controller and episode offsets differ")


def validate_camera(options):
    from panda_deployment.perception.realsense import create_camera
    if options["camera_model"] != "l515" or not options.get("serial"):
        raise ValueError("camera.yaml requires the L515 model and serial")
    camera = create_camera(options)  # No SDK import or device I/O before start().
    if not (Path(options["sdk_package_dir"]) / "__init__.py").is_file():
        raise ValueError("Check camera.yaml sdk_package_dir for L515 pyrealsense2")
    return camera
