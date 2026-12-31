#!/usr/bin/env bash
set -e -o pipefail

if [[ $# == 1 && $1 == --help ]]; then
    cat <<'HELP'
Usage: bash legacy/start_live_policy.sh [options]

  --mode ros|manual|perception  Default: ros
  --camera d455|l515            Default: d455 (existing LIVE_CFG and CAMERA_SERIAL)
  --policy-config YAML          Override the selected camera's policy YAML
  --max-frames N                Stop after N processed frames (default: continuous)
  --no-show                     Disable the live window
  --no-video                    Disable MP4 recording
  --video-fps FPS               Video playback FPS (default: VIDEO_FPS in lab.env)
  --state-estimation-config YAML  Optional shadow diagnostics, as in live_perception.py
  --help                        Show this help

Settings are loaded from configs/local/lab.env. All modes are inference_only.
HELP
    exit 0
fi

PROJECT=$(cd -P -- "$(/usr/bin/dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=scripts/lab_startup_common.sh
source "$PROJECT/scripts/lab_startup_common.sh"
mode=ros
camera=d455
show=(--show)
video=(--save-visualization)
options=()
fps_override=''
policy_override=''
while [[ $# -gt 0 ]]; do
    case $1 in
        --mode|--camera|--max-frames|--video-fps|--state-estimation-config|--policy-config)
            [[ $# -ge 2 && -n $2 && $2 != --* ]] || lab_error "Missing value for $1"
            case $1 in
                --mode) mode=$2 ;;
                --camera) camera=$2 ;;
                --max-frames)
                    [[ $2 =~ ^[0-9]*[1-9][0-9]*$ ]] || lab_error '--max-frames must be a positive integer.'
                    options+=("$1" "$2")
                    ;;
                --video-fps) fps_override=$2 ;;
                --policy-config) policy_override=$(/usr/bin/realpath -m -- "$2") ;;
                --state-estimation-config)
                    # Preserve the caller's relative path before changing directories.
                    options+=("$1" "$(/usr/bin/realpath -m -- "$2")")
                    ;;
            esac
            shift 2
            ;;
        --no-show) show=(); shift ;;
        --no-video) video=(); shift ;;
        *) lab_error "Unknown argument: $1. Use --help." ;;
    esac
done
[[ $mode == ros || $mode == manual || $mode == perception ]] ||
    lab_error '--mode must be ros, manual or perception.'
[[ $camera == d455 || $camera == l515 ]] || lab_error '--camera must be d455 or l515.'

load_lab_config
d455_policy_cfg=${POLICY_CFG:-}
if [[ $camera == l515 ]]; then
    require_absolute L515_LIVE_CFG "${L515_LIVE_CFG:-}"
    require_realsense_serial L515_CAMERA_SERIAL "${L515_CAMERA_SERIAL:-}" l515
    if [[ $mode != perception ]]; then
        require_absolute L515_POLICY_CFG "${policy_override:-${L515_POLICY_CFG:-}}"
    fi
    LIVE_CFG=$L515_LIVE_CFG
    CAMERA_SERIAL=$L515_CAMERA_SERIAL
    POLICY_CFG=${L515_POLICY_CFG:-}
else
    require_realsense_serial CAMERA_SERIAL "${CAMERA_SERIAL:-}" d455
fi
POLICY_CFG=${policy_override:-${POLICY_CFG:-}}
cd -- "$PROJECT"
require_absolute CONDA_SH "${CONDA_SH:-}"
[[ -r $CONDA_SH && -f $CONDA_SH ]] || lab_error "Conda initialization file not found: $CONDA_SH"
[[ -n ${CONDA_ENV:-} ]] || lab_error 'Set CONDA_ENV in configs/local/lab.env.'
require_absolute LIVE_CFG "${LIVE_CFG:-}"
require_absolute FOUNDATIONPOSE_REPO "${FOUNDATIONPOSE_REPO:-}"
FP_CPP_BUILD=${FP_CPP_BUILD:-$FOUNDATIONPOSE_REPO/mycpp/build}
require_absolute FP_CPP_BUILD "$FP_CPP_BUILD"
[[ -d $FP_CPP_BUILD ]] || lab_error "FP_CPP_BUILD does not exist: $FP_CPP_BUILD. Set it to the existing mycpp build directory."
max_jobs=${MAX_JOBS:-}
if [[ -n $max_jobs && ! $max_jobs =~ ^[0-9]*[1-9][0-9]*$ ]]; then
    lab_error 'MAX_JOBS must be a positive integer when set.'
fi
if [[ $mode != perception ]]; then
    require_absolute POLICY_CFG "${POLICY_CFG:-}"
fi

unset PYTHONPATH PYTHONHOME
# shellcheck source=/dev/null
source "$CONDA_SH" || lab_error "Could not initialize Conda from $CONDA_SH"
conda activate "$CONDA_ENV" || lab_error "Could not activate Conda environment: $CONDA_ENV"
python_bin="${CONDA_PREFIX:?Conda did not set CONDA_PREFIX}/bin/python"
[[ -x $python_bin ]] || lab_error "Conda Python not found: $python_bin"
unset PYTHONPATH PYTHONHOME ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_ROOT \
    ROS_PACKAGE_PATH ROS_ETC_DIR ROS_MASTER_URI ROS_IP ROS_HOSTNAME
export PYTHONPATH="$FP_CPP_BUILD:$FOUNDATIONPOSE_REPO"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
if [[ -n $max_jobs ]]; then
    export MAX_JOBS="$max_jobs"
fi
export TORCH_EXTENSIONS_DIR="$LAB_ROOT/.cache/panda-deployment/torch-cu121-sm89"
export WARP_CACHE_PATH="$LAB_ROOT/.cache/panda-deployment/warp-sm89"
export YOLO_CONFIG_DIR="$LAB_ROOT/.cache/panda-deployment/ultralytics"
mkdir -p -- "$TORCH_EXTENSIONS_DIR" "$WARP_CACHE_PATH" "$YOLO_CONFIG_DIR"

if [[ $mode == ros ]]; then
    prepare_state_directory read
fi
video_fps=${fps_override:-${VIDEO_FPS:-20}}

run_dir=$("$python_bin" - "$mode" "$LIVE_CFG" "$FOUNDATIONPOSE_REPO" "${POLICY_CFG:-}" \
    "${ROS_STATE_DIR:-}" "$LAB_ROOT/results" "$CAMERA_SERIAL" "$video_fps" "$camera" "$d455_policy_cfg" \
    "${ROS_STATE_TOPIC:-}" <<'PY'
import math
import sys
import tempfile
import time
from pathlib import Path

mode, live_file, expected_fp, policy_file, ipc, results, serial, fps, camera, d455_policy, ros_topic = sys.argv[1:]
sys.path[:0] = [str(Path.cwd() / "src"), str(Path.cwd())]

try:
    import yaml
except ImportError as exc:
    sys.exit(f"Live startup: Conda Python could not import PyYAML: {exc}")

try:
    from panda_deployment.perception.foundationpose import foundationpose_model_files

    playback_fps = float(fps)
    if not math.isfinite(playback_fps) or playback_fps <= 0:
        raise ValueError("video FPS must be finite and positive")
    perception = yaml.safe_load(Path(live_file).read_text(encoding="utf-8"))
    camera_config = perception.get("live", {}).get("camera", {})
    model = camera_config.get("camera_model")
    if camera == "l515":
        if model != "l515":
            raise ValueError("L515_LIVE_CFG must set live.camera.camera_model: l515")
        from panda_deployment.perception.realsense import create_camera

        create_camera({**camera_config, "serial": serial})
    elif model not in (None, "d455") or camera_config.get("sdk_package_dir") is not None:
        raise ValueError("the D455 launcher needs a D455 profile and the active Python SDK")
    models = perception["models"]
    repository = Path(models["foundationpose_repository"]).expanduser().resolve()
    if repository != Path(expected_fp).resolve():
        raise ValueError(f"LIVE_CFG uses FoundationPose at {repository}; expected {expected_fp}")
    for path in (repository / "estimater.py", Path(models["yolo_weights"]), Path(models["mesh"])):
        if not path.is_file():
            raise FileNotFoundError(f"Perception asset not found: {path}")
    foundationpose_model_files(repository, Path(models["foundationpose_weights"]).expanduser().resolve())

    policy = None
    if mode != "perception":
        from legacy.inference import PolicyInputs, RosPolicyState
        from panda_deployment.lab_policy import TASK

        selected = Path(policy_file).resolve()
        if camera == "l515" and d455_policy and selected == Path(d455_policy).resolve():
            raise ValueError("L515_POLICY_CFG must be separate from the D455 POLICY_CFG")
        policy = yaml.safe_load(selected.read_text(encoding="utf-8"))
        explicit_ros = mode == "ros" and policy["robot_state"]["source"] == "ros1"
        if not explicit_ros and (policy["calibration"]["status"] != "uncalibrated"
                                 or policy["robot_state"]["source"] != "manual"):
            raise ValueError("POLICY_CFG must use uncalibrated calibration and manual robot state")
        inputs = PolicyInputs.from_config(policy)
        if camera == "l515" and inputs.camera_frame != camera_config["frame_id"]:
            raise ValueError("L515_POLICY_CFG must use the L515 optical frame l515_color_optical_frame")
        artifact = (selected.parent / Path(policy["artifact"]).expanduser()).resolve()
        if artifact.is_file():
            from panda_deployment.control_protocol import LAB_REACH_TASK
            from panda_deployment.lab_policy import LabPolicy
            if policy["task"] != LAB_REACH_TASK or inputs.calibration_status != "calibrated":
                raise ValueError("Live checkpoints require calibrated Lab Reach")
            LabPolicy("reach", checkpoint=artifact)
        else:
            for name in ("manifest.json", "model.npz", "parity.npz"):
                if not (artifact / name).is_file():
                    raise FileNotFoundError(f"Policy asset not found: {artifact / name}")
        policy["artifact"] = str(artifact)
        if mode == "ros":
            state = policy["robot_state"]
            if not explicit_ros:
                if policy["task"] != TASK:
                    raise ValueError("select an explicit ROS policy YAML for this task")
                template = Path("legacy/configs/policy_push_cube_ros_smoke.yaml")
                state = yaml.safe_load(template.read_text(encoding="utf-8"))["robot_state"]
                if state["source"] != "ros1" or state["tcp_reference"] != "ee_proxy":
                    raise ValueError(f"{template} must use ros1 and an explicit ee_proxy")
            state["ipc_directory"] = ipc
            if explicit_ros and ros_topic and state.get("topic", ros_topic) != ros_topic:
                raise ValueError("selected policy ROS topic differs from ROS_STATE_TOPIC")
            if ros_topic:
                state["topic"] = ros_topic
            policy["robot_state"] = state
            # Use the local clock for this startup probe; live sampling uses camera receive times.
            row, _ = RosPolicyState(state, Path.cwd(), inputs.world_from_base).sample(time.monotonic_ns())
            if row["failure_code"] == "robot_gripper_unavailable":
                print(f"Live startup: {row['failure_reason']}; action output stays unavailable", file=sys.stderr)
            elif row["failure_code"]:
                raise ValueError(f"ROS Reader not ready ({row['failure_code']}): {row['failure_reason']}. "
                                 "Check scripts/start_ros_reader.sh and wait for fresh state samples.")

    root = Path(results)
    root.mkdir(parents=True, exist_ok=True)
    camera_prefix = "d456" if camera == "d455" else "l515"
    prefix = f"{camera_prefix}-perception." if mode == "perception" else f"{camera_prefix}-{mode}-policy."
    output = Path(tempfile.mkdtemp(prefix=prefix, dir=root))
    (output / "camera.yaml").write_text(yaml.safe_dump({"serial": serial}), encoding="utf-8")
    if policy is not None:
        (output / "policy_config.yaml").write_text(yaml.safe_dump(policy, sort_keys=False), encoding="utf-8")
    print(output)
except (ImportError, KeyError, OSError, TypeError, ValueError, yaml.YAMLError) as exc:
    sys.exit(f"Live startup: {exc}")
PY
)

policy_options=()
if [[ $mode != perception ]]; then
    policy_options=(--policy-config "$run_dir/policy_config.yaml")
fi
printf 'Results: %s\n' "$run_dir"
# Keep tee open on Ctrl+C while the foreground Python process flushes its outputs.
trap ':' INT
set +e
"$python_bin" -u -c '
import runpy
import sys
from pathlib import Path

build = Path(sys.argv[1]).resolve()
sys.argv = sys.argv[2:]
try:
    # Keep this module cached when FoundationPose adjusts sys.path during import.
    import mycpp

    origin = getattr(mycpp, "__file__", None)
    if not origin or not Path(origin).is_file() or not Path(origin).parent.resolve().is_relative_to(build):
        raise ImportError(f"mycpp.__file__={origin!r} is outside the configured build or missing")
    if not callable(getattr(mycpp, "cluster_poses", None)):
        raise ImportError(f"mycpp.cluster_poses is not callable in {origin}")
except (ImportError, OSError) as exc:
    sys.exit(f"FoundationPose mycpp check failed for FP_CPP_BUILD={build}: {exc}. "
             "Use the existing build for the activated Conda Python.")
print(f"FoundationPose mycpp: {origin}")
runpy.run_path(sys.argv[0], run_name="__main__")
' "$FP_CPP_BUILD" legacy/live_perception.py --config "$LIVE_CFG" \
    --backend panda_deployment.perception.realsense:create_camera \
    --backend-config "$run_dir/camera.yaml" --output "$run_dir" --video-fps "$video_fps" \
    "${policy_options[@]}" "${show[@]}" "${video[@]}" "${options[@]}" \
    2>&1 | tee -i "$run_dir/run.log"
statuses=("${PIPESTATUS[@]}")
(( statuses[0] == 0 )) || exit "${statuses[0]}"
exit "${statuses[1]}"
