import json
import os
import shlex
import shutil
import signal
import subprocess
import sys
import time
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from panda_deployment.control_protocol import HARDWARE_STATE_TOPIC, RobotMeasurement, RobotState, encode
from panda_deployment.robot_state import read_snapshot
from scripts.panda_hardware_controller import load_preview_adapter


ROOT = Path(__file__).resolve().parents[1]
LAUNCHERS = {"live": "start_live_policy.sh", "reader": "start_ros_reader.sh"}


@pytest.fixture
def lab(tmp_path):
    project = tmp_path / "panda deployment"
    scripts = project / "scripts"
    scripts.mkdir(parents=True)
    for name in (*LAUNCHERS.values(), "lab_startup_common.sh", "ros_state_reader.py"):
        source = "legacy" if name == LAUNCHERS["live"] else "scripts"
        shutil.copyfile(ROOT / source / name, scripts / name)
    (project / "src").symlink_to(ROOT / "src", target_is_directory=True)
    (project / "configs" / "local").mkdir(parents=True)
    (project / "legacy/configs").mkdir(parents=True)
    for source in (ROOT / "legacy/configs").glob("policy_push_cube*_smoke.yaml"):
        shutil.copyfile(source, project / "legacy/configs" / source.name)
    for path in ("manifest.json", "model.npz", "parity.npz"):
        asset = project / "artifacts" / "panda-push-cube-1000448" / path
        asset.parent.mkdir(parents=True, exist_ok=True)
        asset.touch()

    fp = tmp_path / "private FoundationPose"
    checkout_build = fp / "mycpp" / "build"
    checkout_build.mkdir(parents=True)
    (checkout_build / "mycpp.py").write_text("def cluster_poses(): return 'checkout build'\n")
    cpp_build = tmp_path / "independent FoundationPose" / "mycpp" / "build"
    cpp_build.mkdir(parents=True)
    (cpp_build / "mycpp.py").write_text("def cluster_poses(): return 'configured build'\n")
    (fp / "estimater.py").write_text("""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent / 'mycpp' / 'build'))
import mycpp
""")
    for run in ("2024-01-11-20-02-45", "2023-10-28-18-33-37"):
        weights = fp / "weights" / run
        weights.mkdir(parents=True)
        (weights / "config.yml").touch()
        (weights / "model_best.pth").touch()
    yolo = tmp_path / "weights.pt"
    yolo.touch()
    mesh = tmp_path / "cube.obj"
    mesh.touch()
    live = project / "configs" / "local" / "validated.yaml"
    live.write_text(yaml.safe_dump({"models": {"foundationpose_repository": str(fp),
                                             "foundationpose_weights": str(fp / "weights"),
                                             "yolo_weights": str(yolo), "mesh": str(mesh)}}))

    conda = tmp_path / "conda"
    (conda / "bin").mkdir(parents=True)
    (conda / "bin" / "python").symlink_to(sys.executable)
    conda_sh = conda / "conda.sh"
    conda_sh.write_text(f"""
        conda() {{
            [[ $1 == activate && $2 == metaworld ]] || return 42
            export CONDA_PREFIX={shlex.quote(str(conda))}
            export PYTHONPATH=/mock-ros/dist-packages
        }}
    """)
    for name in ("__init__.py", "inference.py"):
        shutil.copyfile(ROOT / "legacy" / name, project / "legacy" / name)
    (project / "legacy/live_perception.py").write_text("""
import argparse
import json
import os
from pathlib import Path
import time

parser = argparse.ArgumentParser()
for path_option in ('config', 'backend-config', 'output', 'policy-config', 'state-estimation-config'):
    parser.add_argument('--' + path_option, type=Path)
parser.add_argument('--backend')
parser.add_argument('--video-fps', type=float)
parser.add_argument('--max-frames', type=int)
parser.add_argument('--show', action='store_true')
parser.add_argument('--save-visualization', action='store_true')
args = parser.parse_args()
assert Path.cwd() == Path(__file__).resolve().parents[1]
build, repository = map(Path, os.environ['PYTHONPATH'].split(os.pathsep))
assert 'PYTHONHOME' not in os.environ
import estimater

assert Path(estimater.__file__).parent == repository
assert Path(estimater.mycpp.__file__).parent == build
assert callable(estimater.mycpp.cluster_poses)
assert 'ROS_MASTER_URI' not in os.environ and 'ROS_IP' not in os.environ
assert os.environ['PYTHONNOUSERSITE'] == os.environ['PYTHONDONTWRITEBYTECODE'] == '1'
cache_paths = {key: Path(os.environ[key]) for key in ('TORCH_EXTENSIONS_DIR', 'WARP_CACHE_PATH', 'YOLO_CONFIG_DIR')}
assert all(path.is_dir() for path in cache_paths.values())
assert args.backend == 'panda_deployment.perception.realsense:create_camera'
assert args.config.name in ('validated.yaml', 'l515.yaml')
assert args.backend_config == args.output / 'camera.yaml'
for name in ('config.yaml', 'live_results.jsonl', 'live_metrics.json', 'live_tracking.mp4'):
    assert not (args.output / name).exists()
print('mock live launched', flush=True)
try:
    if os.getenv('MOCK_LIVE_WAIT'):
        (args.output / 'live_results.jsonl').touch()
        while True:
            time.sleep(0.1)
except KeyboardInterrupt:
    print('mock camera and video writer released', flush=True)
finally:
    metrics = {**vars(args), 'mycpp': estimater.mycpp.cluster_poses(), 'max_jobs': os.getenv('MAX_JOBS'),
               'cache_paths': cache_paths}
    (args.output / 'live_metrics.json').write_text(json.dumps(metrics, default=str))
raise SystemExit(int(os.getenv('MOCK_LIVE_EXIT', '0')))
""")

    ros = tmp_path / "ros"
    (ros / "std_msgs").mkdir(parents=True)
    (ros / "std_msgs" / "__init__.py").touch()
    (ros / "std_msgs" / "msg.py").write_text(
        "class Float32MultiArray:\n    _type = 'std_msgs/Float32MultiArray'\n"
        "class String:\n    _type = 'std_msgs/String'\n"
    )
    (ros / "rosgraph.py").write_text("""
import os
from pathlib import Path

class Master:
    def __init__(self, caller_id):
        assert caller_id == '/panda_deployment_preflight'
        assert os.environ['ROS_MASTER_URI'] == 'http://127.0.0.1:9/'
        assert os.environ['ROS_IP'] == '127.0.0.1'

    def getPublishedTopics(self, subgraph):
        assert subgraph == ''
        flag = Path(__file__).with_name('master')
        mode = flag.read_text() if flag.exists() else 'ok'
        if mode == 'down':
            raise ConnectionRefusedError('mock Master unavailable')
        if mode == 'hardware':
            return [['/panda_hardware/state', 'std_msgs/String']]
        return [['/robot_cur_pose', 'std_msgs/Float32MultiArray' if mode == 'ok' else 'std_msgs/String']]
""")
    (ros / "rospy.py").write_text("""
import json
import os
import signal
import threading
from pathlib import Path
from types import SimpleNamespace

def init_node(name, *, anonymous, disable_rosout, disable_rostime):
    assert name == 'panda_deployment_state_reader'
    assert anonymous and disable_rosout and disable_rostime
    assert Path(os.environ['ROS_LOG_DIR']).parts[-2:] == ('state', 'ros-log')

def on_shutdown(callback):
    signal.signal(signal.SIGINT, lambda *_: callback())

def is_shutdown():
    return False

class Subscriber:
    def __init__(self, topic, msg_type, callback, queue_size):
        assert (topic, msg_type._type) in (('/robot_cur_pose', 'std_msgs/Float32MultiArray'),
                                          ('/panda_hardware/state', 'std_msgs/String'))
        assert queue_size == 1
        self.hardware = topic == '/panda_hardware/state'
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.publish, args=(callback,), daemon=True)
        self.thread.start()

    def publish(self, callback):
        packet = json.loads(Path(__file__).with_name('hardware_state').read_text()) if self.hardware else None
        while not self.stop.wait(0.01):
            if not Path(__file__).with_name('pause').exists():
                if packet is not None:
                    packet['payload']['sequence'] += 1
                    data = json.dumps(packet)
                else:
                    data = [0.42, -0.03, 0.31, 0, 0, 1.25, 0.07]
                callback(SimpleNamespace(data=data))

    def get_num_connections(self):
        return 1

    def unregister(self):
        self.stop.set()
        self.thread.join()
        print('mock subscriber unregistered', flush=True)
""")
    ros_setup = ros / "setup.bash"
    ros_setup.write_text(f"""
        [[ $# == 0 && $PATH == /usr/bin:/bin && -z $PYTHONHOME && -z $PYTHONPATH && -z $CONDA_PREFIX ]] || return 42
        export PYTHONPATH={shlex.quote(str(ros))}
        export ROS_MASTER_URI=http://unused.invalid/ ROS_IP=unused
    """)

    ipc = tmp_path / ".runtime" / "state"
    config = project / "configs" / "local" / "lab.env"
    values = {"LAB_ROOT": tmp_path, "CONDA_SH": conda_sh, "CONDA_ENV": "metaworld", "ROS_SETUP": ros_setup,
              "ROS_MASTER_URI": "http://127.0.0.1:9/", "ROS_IP": "127.0.0.1", "ROS_STATE_DIR": ipc,
              "LIVE_CFG": live, "POLICY_CFG": project / "legacy" / "configs" / "policy_push_cube_smoke.yaml",
              "FOUNDATIONPOSE_REPO": fp, "FP_CPP_BUILD": cpp_build,
              "CAMERA_SERIAL": "123456789012", "VIDEO_FPS": 20}
    config.write_text("".join(f"{key}={shlex.quote(str(value))}\n" for key, value in values.items()))
    config.chmod(0o600)
    env = {**os.environ, "PYTHONHOME": "/mock-ros", "PYTHONPATH": "/mock-ros/dist-packages",
           "ROS_MASTER_URI": "http://unused.invalid/", "ROS_IP": "unused", "CONDA_PREFIX": "/other-mock-conda"}
    return SimpleNamespace(project=project, config=config, root=tmp_path, env=env, ipc=ipc, ros=ros, cpp_build=cpp_build,
                           ros_setup=ros_setup, conda_sh=conda_sh, yolo=yolo, live=live, values=values)


def command(lab, launcher, *args):
    return ["bash", str(lab.project / "scripts" / LAUNCHERS[launcher]), *args]


def run(lab, launcher, *args):
    return subprocess.run(command(lab, launcher, *args), cwd=lab.root, env=lab.env,
                          capture_output=True, text=True, timeout=10)


def result_directory(result, serial="123456789012"):
    assert result.returncode == 0, result.stderr
    line = next(line for line in result.stdout.splitlines() if line.startswith("Results: "))
    output = Path(line.removeprefix("Results: "))
    assert "mock live launched" in (output / "run.log").read_text()
    assert yaml.safe_load((output / "camera.yaml").read_text()) == {"serial": serial}
    return output, json.loads((output / "live_metrics.json").read_text())


def wait_for(predicate):
    deadline = time.monotonic() + 6
    while time.monotonic() < deadline:
        try:
            value = predicate()
        except FileNotFoundError:
            pass
        else:
            if value:
                return value
        time.sleep(0.01)
    pytest.fail("mock subprocess did not become ready")


@contextmanager
def foreground(lab, launcher, *args):
    with subprocess.Popen(command(lab, launcher, *args), cwd=lab.root, env=lab.env, text=True,
                          stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True) as proc:
        try:
            yield proc
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.communicate(timeout=5)


@pytest.mark.parametrize("launcher", LAUNCHERS)
def test_missing_config_and_help(lab, launcher):
    lab.config.unlink()
    assert run(lab, launcher, "--help").returncode == 0
    result = run(lab, launcher)
    assert result.returncode == 1 and "Missing" in result.stderr and "lab.env" in result.stderr


@pytest.mark.parametrize("failure, message", [
    ("missing-setup", "Conda initialization file not found"),
    ("source", "Could not initialize Conda"),
    ("activate", "Could not activate Conda"),
    ("asset", "Perception asset not found"),
    ("private-repo", "expected"),
    ("artifact", "Policy asset not found"),
])
def test_live_preflight_failures(lab, failure, message):
    if failure == "missing-setup":
        lab.conda_sh.unlink()
    elif failure == "source":
        lab.conda_sh.write_text("return 42\n")
    elif failure == "activate":
        lab.conda_sh.write_text("conda() { return 42; }\n")
    elif failure == "asset":
        lab.yolo.unlink()
    elif failure == "private-repo":
        cfg = yaml.safe_load(lab.live.read_text())
        cfg["models"]["foundationpose_repository"] = str(lab.root / "shared FoundationPose")
        lab.live.write_text(yaml.safe_dump(cfg))
    else:
        (lab.project / "artifacts" / "panda-push-cube-1000448" / "model.npz").unlink()
    result = run(lab, "live", "--mode", "manual")
    assert result.returncode != 0 and message in result.stderr
    assert not (lab.root / "results").exists()


def test_live_uses_configured_mycpp_and_reuses_caches(lab):
    lab.config.write_text(lab.config.read_text() + "MAX_JOBS=2\n")
    lab.env["MAX_JOBS"] = "4"
    cache = lab.root / ".cache" / "panda-deployment"
    paths = {"TORCH_EXTENSIONS_DIR": cache / "torch-cu121-sm89", "WARP_CACHE_PATH": cache / "warp-sm89",
             "YOLO_CONFIG_DIR": cache / "ultralytics"}
    markers = [path / "existing-cache-entry" for path in paths.values()]
    for marker in markers:
        marker.parent.mkdir(parents=True)
        marker.write_text("existing")
    output, options = result_directory(run(lab, "live", "--mode", "perception"))
    assert options["mycpp"] == "configured build" and options["max_jobs"] == "2"
    assert options["cache_paths"] == {name: str(path) for name, path in paths.items()}
    assert f"FoundationPose mycpp: {lab.cpp_build / 'mycpp.py'}" in (output / "run.log").read_text()
    assert all(marker.read_text() == "existing" for marker in markers)


def test_live_can_use_checkout_mycpp_build(lab):
    lab.config.write_text(lab.config.read_text() + "FP_CPP_BUILD=\n")
    _, options = result_directory(run(lab, "live", "--mode", "perception"))
    assert options["mycpp"] == "checkout build"


@pytest.mark.parametrize("failure, message", [
    ("missing-build", "FP_CPP_BUILD does not exist"),
    ("missing-module", "mycpp.__file__"),
    ("invalid-api", "mycpp.cluster_poses is not callable"),
    ("invalid-jobs", "MAX_JOBS must be a positive integer"),
])
def test_live_rejects_invalid_mycpp_setup(lab, failure, message):
    module = lab.cpp_build / "mycpp.py"
    if failure == "missing-build":
        shutil.rmtree(lab.cpp_build)
    elif failure == "missing-module":
        module.unlink()
    elif failure == "invalid-api":
        module.write_text("cluster_poses = None\n")
    else:
        lab.config.write_text(lab.config.read_text() + "MAX_JOBS=0\n")
    result = run(lab, "live", "--mode", "perception")
    assert result.returncode == 1 and message in result.stderr + result.stdout
    assert "mock live launched" not in result.stdout


@pytest.mark.parametrize("case, message", [
    ("missing", "ROS Noetic setup file not found"),
    ("imports", "ROS Noetic imports failed"),
    ("down", "Cannot reach ROS Master"),
    ("type", "found std_msgs/String"),
])
def test_ros_preflight_failures(lab, case, message):
    if case == "missing":
        lab.ros_setup.unlink()
    elif case == "imports":
        (lab.ros / "rospy.py").write_text("raise ImportError('mock missing rospy')\n")
    else:
        (lab.ros / "master").write_text(case)
    result = run(lab, "reader")
    assert result.returncode == 1 and message in result.stderr
    assert not lab.ipc.exists()


def test_manual_and_perception_keep_separate_outputs_without_ros(lab):
    lab.ros_setup.unlink()
    manual = Path(lab.values["POLICY_CFG"])
    original = manual.read_text()
    first, options = result_directory(run(lab, "live", "--mode", "manual", "--max-frames", "200", "--no-show"))
    assert options["max_frames"] == 200 and not options["show"] and options["save_visualization"]
    assert options["video_fps"] == 20
    copy = yaml.safe_load((first / "policy_config.yaml").read_text())
    expected = yaml.safe_load(original)
    expected["artifact"] = str((manual.parent / expected["artifact"]).resolve())
    assert copy == expected and manual.read_text() == original

    manual.unlink()
    second, options = result_directory(run(lab, "live", "--mode", "perception", "--no-video", "--video-fps", "30"))
    assert options["max_frames"] is None and options["show"] and not options["save_visualization"]
    assert options["video_fps"] == 30
    assert options["policy_config"] is None and not (second / "policy_config.yaml").exists()
    assert first != second and (first / "policy_config.yaml").is_file() and not lab.ipc.exists()


def test_l515_uses_separate_profiles_in_all_launcher_modes(lab):
    live = yaml.safe_load(lab.live.read_text())
    live.update(yaml.safe_load((ROOT / "configs" / "realsense_l515.yaml").read_text()))
    l515_live = lab.live.with_name("l515.yaml")
    l515_live.write_text(yaml.safe_dump(live))
    d455_policy = Path(lab.values["POLICY_CFG"])
    l515_policy = d455_policy.with_name("l515-policy.yaml")
    policy = yaml.safe_load(d455_policy.read_text())
    policy["calibration"]["camera_frame"] = "l515_color_optical_frame"
    l515_policy.write_text(yaml.safe_dump(policy))
    serial = "TestA123b456"
    with lab.config.open("a") as env:
        for key, value in {"L515_LIVE_CFG": l515_live, "L515_CAMERA_SERIAL": serial,
                           "L515_POLICY_CFG": l515_policy}.items():
            env.write(f"{key}={shlex.quote(str(value))}\n")

    def assert_l515(mode):
        output, options = result_directory(run(lab, "live", "--camera", "l515", "--mode", mode), serial)
        assert output.name.startswith(f"l515-{mode}") and options["config"] == str(l515_live)
        if mode == "perception":
            assert options["policy_config"] is None
        else:
            config = yaml.safe_load((output / "policy_config.yaml").read_text())
            assert config["calibration"] == policy["calibration"]
            assert config["robot_state"]["source"] == ("ros1" if mode == "ros" else "manual")

    assert_l515("perception")
    assert_l515("manual")
    with foreground(lab, "reader"):
        wait_for(lambda: read_snapshot(lab.ipc)["reader_status"] == "receiving")
        assert_l515("ros")
    _, default = result_directory(run(lab, "live", "--mode", "perception"))
    _, d455 = result_directory(run(lab, "live", "--camera", "d455", "--mode", "perception"))
    assert default["config"] == d455["config"] == str(lab.live)

    l515_policy.write_text(d455_policy.read_text())
    missing_frame = run(lab, "live", "--camera", "l515", "--mode", "manual")
    assert missing_frame.returncode == 1 and "l515_color_optical_frame" in missing_frame.stderr
    with lab.config.open("a") as env:
        env.write(f"L515_POLICY_CFG={shlex.quote(str(d455_policy))}\n")
    shared_policy = run(lab, "live", "--camera", "l515", "--mode", "manual")
    assert shared_policy.returncode == 1 and "must be separate" in shared_policy.stderr


@pytest.mark.parametrize("serial", ["", "REPLACE_WITH_L515_SERIAL", "SERIAL", "Test A123", "A-123", "A/123", "Ä123"])
def test_l515_rejects_empty_placeholder_and_invalid_serials(lab, serial):
    with lab.config.open("a") as env:
        env.write(f"L515_LIVE_CFG={shlex.quote(str(lab.live))}\nL515_CAMERA_SERIAL={shlex.quote(serial)}\n")
    result = run(lab, "live", "--camera", "l515", "--mode", "perception")
    assert result.returncode == 1 and "Set L515_CAMERA_SERIAL to the actual L515 serial" in result.stderr


def test_d455_serial_validation_remains_numeric(lab):
    with lab.config.open("a") as env:
        env.write("CAMERA_SERIAL=TestA123b456\n")
    result = run(lab, "live", "--mode", "perception")
    assert result.returncode == 1 and "Set CAMERA_SERIAL to the actual D455 serial" in result.stderr


def test_ipc_path_rejects_missing_insecure_and_symlink_directories(lab):
    missing = run(lab, "live")
    assert missing.returncode == 1 and "Start scripts/start_ros_reader.sh first" in missing.stderr
    lab.ipc.mkdir(mode=0o755, parents=True)
    for launcher in LAUNCHERS:
        insecure = run(lab, launcher)
        assert insecure.returncode == 1 and "owned by you and private" in insecure.stderr
    lab.ipc.rename(lab.root / "target")
    (lab.root / "target").chmod(0o700)
    lab.ipc.symlink_to(lab.root / "target", target_is_directory=True)
    for launcher in LAUNCHERS:
        linked = run(lab, launcher)
        assert linked.returncode == 1 and "symlinks" in linked.stderr
    lab.ipc.unlink()
    lab.config.write_text(lab.config.read_text() + "ROS_STATE_DIR=/usr/bin\n")
    foreign = run(lab, "reader")
    assert foreign.returncode == 1 and "owned by you and private" in foreign.stderr


def test_ros_mode_duplicate_stale_stop_and_restart(lab):
    def receiving():
        state = read_snapshot(lab.ipc)
        return state if state["reader_status"] == "receiving" else None

    def stop(reader):
        os.killpg(reader.pid, signal.SIGINT)
        stdout, stderr = reader.communicate(timeout=5)
        assert reader.returncode == 0, stderr
        assert "mock subscriber unregistered" in stdout
        assert read_snapshot(lab.ipc)["reader_status"] == "stopped"

    with foreground(lab, "reader") as reader:
        first = wait_for(receiving)
        assert lab.ipc.stat().st_mode & 0o777 == 0o700
        lock_inode = (lab.ipc / "reader.lock").stat().st_ino
        duplicate = run(lab, "reader")
        assert duplicate.returncode == 1 and "ROS state Reader already running" in duplicate.stderr
        assert read_snapshot(lab.ipc)["session_id"] == first["session_id"]

        output, options = result_directory(run(lab, "live"))
        manual_file = Path(lab.values["POLICY_CFG"])
        expected = yaml.safe_load(manual_file.read_text())
        expected["artifact"] = str((manual_file.parent / expected["artifact"]).resolve())
        template = yaml.safe_load((lab.project / "legacy" / "configs" / "policy_push_cube_ros_smoke.yaml").read_text())
        expected["robot_state"] = {**template["robot_state"], "ipc_directory": str(lab.ipc)}
        assert yaml.safe_load((output / "policy_config.yaml").read_text()) == expected
        assert options["show"] and options["save_visualization"]

        pause = lab.ros / "pause"
        pause.touch()
        wait_for(lambda: time.monotonic_ns() - read_snapshot(lab.ipc)["received_monotonic_ns"] > 250_000_000)
        stale = run(lab, "live")
        assert stale.returncode == 1 and "robot_state_stale" in stale.stderr
        stop(reader)

    stopped = run(lab, "live")
    assert stopped.returncode == 1 and "reader status is stopped" in stopped.stderr
    with foreground(lab, "reader") as reader:
        wait_for(lambda: read_snapshot(lab.ipc)["reader_status"] == "waiting")
        waiting = run(lab, "live")
        assert waiting.returncode == 1 and "reader status is waiting" in waiting.stderr
        pause.unlink()
        restarted = wait_for(receiving)
        assert restarted["session_id"] != first["session_id"]
        assert (lab.ipc / "reader.lock").stat().st_ino == lock_inode
        second, _ = result_directory(run(lab, "live", "--no-show", "--max-frames", "200"))
        assert second != output
        os.killpg(reader.pid, signal.SIGKILL)
        reader.communicate(timeout=5)
        exited = run(lab, "live")
        assert exited.returncode == 1 and "reader status is exited" in exited.stderr


def test_hardware_reader_starts_diagnostics_without_gripper_width(lab):
    with lab.config.open("a") as env:
        env.write(f"ROS_STATE_TOPIC={HARDWARE_STATE_TOPIC}\n")
    (lab.ros / "master").write_text("hardware")
    measured = RobotMeasurement(1, (0.25, 0.125, 0.5), (0, 0, 0, 1), (0,) * 7, (0,) * 7,
                                (0,) * 6, None, robot_mode="Idle")
    (lab.ros / "hardware_state").write_text(encode(RobotState("test", 1, 1, "disarmed", True, measured)))
    with foreground(lab, "reader"):
        wait_for(lambda: read_snapshot(lab.ipc)["controller_state"])
        snapshot = read_snapshot(lab.ipc)
        assert snapshot["topic"] == HARDWARE_STATE_TOPIC and snapshot["raw_pose7"] is None
        assert snapshot["controller_state"]["measurement"]["gripper_width_m"] is None
        started = run(lab, "live", "--mode", "ros", "--max-frames", "2")
        output, _ = result_directory(started)
        assert "does not report gripper width" in started.stderr
        config = yaml.safe_load((output / "policy_config.yaml").read_text())
        assert config["robot_state"]["topic"] == HARDWARE_STATE_TOPIC
        assert config["robot_state"]["tcp_offset_ee_m"] == [0.0, 0.0, -0.099]


@pytest.mark.parametrize("canonicalize", [False, True])
def test_ros_launcher_selects_explicit_reach_profile(lab, canonicalize):
    with lab.config.open("a") as env:
        env.write(f"ROS_STATE_TOPIC={HARDWARE_STATE_TOPIC}\n")
    (lab.ros / "master").write_text("hardware")
    measured = RobotMeasurement(1, (0.25, 0.125, 0.5), (0, 0, 0, 1), (0,) * 7, (0,) * 7,
                                (0,) * 6, 0.04, robot_mode="Idle")
    (lab.ros / "hardware_state").write_text(encode(RobotState("test", 1, 1, "disarmed", True, measured)))
    template = ROOT / "legacy" / "configs" / "policy_reach_cube_ros_smoke.yaml"
    policy_path = lab.project / "legacy" / "configs" / template.name
    policy = yaml.safe_load(template.read_text())
    assert policy["canonicalize_cube_orientation"] is False
    policy["canonicalize_cube_orientation"] = canonicalize
    policy_path.write_text(yaml.safe_dump(policy))
    artifact = (policy_path.parent / policy["artifact"]).resolve()
    artifact.mkdir()
    for name in ("manifest.json", "model.npz", "parity.npz"):
        (artifact / name).touch()
    with foreground(lab, "reader"):
        wait_for(lambda: read_snapshot(lab.ipc)["controller_state"])
        output, _ = result_directory(run(lab, "live", "--mode", "ros", "--policy-config", str(policy_path)))
        effective = output / "policy_config.yaml"
        selected = yaml.safe_load(effective.read_text())
    assert selected["task"] == "panda-reach-v3" and selected["artifact"] == str(artifact)
    assert selected["canonicalize_cube_orientation"] is canonicalize
    assert selected["goal"] == policy["goal"]
    assert selected["robot_state"] == {**policy["robot_state"], "ipc_directory": str(lab.ipc)}
    original_adapter = load_preview_adapter(template)
    action = [0.2, 0.3, -0.5, 0.4]
    seed = (0, 0.6, 0.2)
    for path in (policy_path, effective):
        adapter = load_preview_adapter(path)
        assert adapter.policy_task == original_adapter.policy_task and adapter.control == original_adapter.control
        assert adapter.preview(action, seed_tcp_world_m=seed) == original_adapter.preview(action, seed_tcp_world_m=seed)


def test_live_propagates_exit_and_flushes_on_ctrl_c(lab):
    lab.env["MOCK_LIVE_EXIT"] = "27"
    failed = run(lab, "live", "--mode", "perception")
    assert failed.returncode == 27 and "mock live launched" in failed.stdout
    lab.env["MOCK_LIVE_EXIT"] = "0"
    lab.env["MOCK_LIVE_WAIT"] = "1"
    with foreground(lab, "live", "--mode", "perception", "--no-show") as live:
        marker = wait_for(lambda: next((lab.root / "results").glob("*/live_results.jsonl"), None))
        os.killpg(live.pid, signal.SIGINT)
        stdout, stderr = live.communicate(timeout=5)
        assert live.returncode == 0, stderr
        assert "mock camera and video writer released" in stdout
        assert "mock camera and video writer released" in (marker.parent / "run.log").read_text()
        assert (marker.parent / "live_metrics.json").is_file()
        with pytest.raises(ProcessLookupError):
            os.killpg(live.pid, 0)
