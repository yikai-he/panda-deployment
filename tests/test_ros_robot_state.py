import fcntl
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from panda_deployment.control_protocol import ACTION_PREVIEW_TTL_NS, REACH_TASK
from panda_deployment.robot_state import LatestStateWriter, gripper_ratio, parse_pose7, read_snapshot
from scripts import ros_state_reader

ROOT = Path(__file__).resolve().parents[1]
POSE = [0.42, -0.03, 0.31, 0.0, 0.0, 1.25, 0.07]


@pytest.mark.parametrize("values", [[], POSE[:6], [*POSE[:6], float("nan")], [*POSE[:6], float("inf")],
                                    [*POSE[:6], "0.08"], [*POSE[:6], True]])
def test_pose7_rejects_malformed_ros_data(values):
    with pytest.raises(ValueError):
        parse_pose7(values)


def test_atomic_writer_retains_raw_width_and_counts_invalid_messages(tmp_path):
    with pytest.raises(FileNotFoundError):
        read_snapshot(tmp_path)
    with LatestStateWriter(tmp_path) as writer:
        assert read_snapshot(tmp_path)["reader_status"] == "waiting"
        with pytest.raises(BlockingIOError):
            with LatestStateWriter(tmp_path):
                pytest.fail("second writer acquired the same state directory")
        writer.receive(tuple(POSE))
        assert read_snapshot(tmp_path)["raw_pose7"] == POSE
        writer.receive([*POSE[:6], -0.001])
        state = read_snapshot(tmp_path)
        assert state["raw_pose7"][-1] == -0.001 and "width" in state["message_error"]
        assert state["sequence"] == 2 and state["valid_messages"] == state["invalid_messages"] == 1
        assert state["receive_hz"] > 0 and state["max_interval_ms"] == state["mean_interval_ms"]
        writer.receive([float("nan")] * 7)
        state = read_snapshot(tmp_path)
        assert state["raw_pose7"] is None and state["invalid_messages"] == 2
        writer.mark_disconnected()
        assert read_snapshot(tmp_path)["reader_status"] == "disconnected"
    assert read_snapshot(tmp_path)["reader_status"] == "stopped"
    with LatestStateWriter(tmp_path):
        new = read_snapshot(tmp_path)
        assert new["sequence"] == 0 and new["session_id"] != state["session_id"]
    assert sorted(p.name for p in tmp_path.iterdir()) == ["latest.json", "reader.lock"]


def test_gripper_scale_bounds_and_float32_rounding():
    assert gripper_ratio(0.08) == pytest.approx(0.94117647)
    assert gripper_ratio(0) == 0 and gripper_ratio(0.0850000009) == 1
    for invalid in (-0.001, 0.086, float("inf"), float("nan")):
        with pytest.raises(ValueError, match="width"):
            gripper_ratio(invalid)


def test_refuses_nonprivate_directory_and_nonregular_snapshot(tmp_path):
    tmp_path.chmod(0o755)
    with pytest.raises(ValueError, match="private"):
        with LatestStateWriter(tmp_path):
            pass
    tmp_path.chmod(0o700)
    os.mkfifo(tmp_path / "latest.json")
    with pytest.raises(ValueError, match="regular"):
        read_snapshot(tmp_path)


def test_preview_log_sends_only_one_new_valid_live_action(tmp_path, monkeypatch):
    path = tmp_path / "live_results.jsonl"
    now = time.monotonic_ns()
    policy = {"execution_mode": "inference_only", "action_valid": True, "action_ready_monotonic_ns": now,
              "action": [0, 0, 0, 1], "robot_state": {"controller_status": "armed"}}

    def row(**changes):
        return json.dumps({"policy": dict(policy, **changes)}) + "\n"

    path.write_text(row() + '{"policy":', encoding="utf-8")
    fragments = iter(("null}\n" + row(action_ready_monotonic_ns=now - ACTION_PREVIEW_TTL_NS - 1),
                      row(action_valid=False) + row(action=[0.1, 0, 0, 1]) + row(action=[0.2, 0, 0, 0])))

    def append_next(_):
        with path.open("a", encoding="utf-8") as file:
            file.write(next(fragments))

    monkeypatch.setattr(ros_state_reader, "time", SimpleNamespace(
        monotonic=lambda: 0, monotonic_ns=lambda: now, sleep=append_next,
    ))
    result = ros_state_reader.wait_for_policy_action(path, SimpleNamespace(is_shutdown=lambda: False))
    assert result["action"] == [0.1, 0, 0, 1]


@pytest.mark.parametrize("options", [
    {}, {"action": [0] * 4, "live_log": Path("preview")},
    {"execute_task_log": Path("task"), "live_log": Path("preview")},
    {"execute_task_log": Path("task"), "action": [0] * 4},
    {"execute_task_log": False}, {"live_log": Path("preview"), "wait_task": object()},
])
def test_mixed_reader_modes_fail_before_ros(options):
    ros = Mock()
    with pytest.raises(ValueError):
        ros_state_reader.send_action_preview(ros, str, None, **options)
    assert not ros.mock_calls


def test_task_log_opens_before_authorization_and_keeps_cursor(tmp_path, monkeypatch):
    log = tmp_path / "frames.jsonl"
    log.write_text('{"policy":{"old":true}}\n')
    ros = Mock()
    ros.Publisher.return_value.get_num_connections.return_value = 1
    ros.Subscriber.return_value.get_num_connections.return_value = 1

    def authorize(directory, status):
        assert status == "armed"
        with log.open("a") as stream:
            stream.write('{"policy":{"fresh":true}}\n')
        return {"session_id": "test"}

    def send(*args, rows, record):
        assert next(rows) == {"fresh": True}
        rows.close()
        return "done"

    monkeypatch.setattr(ros_state_reader, "fresh_controller_snapshot", authorize)
    monkeypatch.setattr(ros_state_reader, "send_task_actions", send)
    assert ros_state_reader.send_action_preview(ros, str, tmp_path, execute_task_log=log) == "done"
    ros.Publisher.return_value.publish.assert_not_called()


def test_latest_reach_log_ignores_only_benign_between_decision_rows(tmp_path):
    log = tmp_path / "live_results.jsonl"
    log.touch()
    rows = ros_state_reader.live_policy_rows(log, latest=True)
    assert next(rows) is None

    def append(*policies):
        with log.open("a") as out:
            for policy in policies:
                out.write(json.dumps({"policy": {"task": REACH_TASK, **policy}}) + "\n")

    skip = {"action_valid": False, "decision_skipped": True}
    action = {"action_valid": True, "action": [0.2, 0, 0, 0]}
    append(action, skip)
    assert next(rows) == {"task": REACH_TASK, **action}
    append(action, {"action_valid": False, "failure_code": "invalid_pose"}, skip)
    assert next(rows)["failure_code"] == "invalid_pose"
    append(skip)
    assert next(rows) is None
    rows.close()


def test_reader_cli_across_processes_with_mock_rospy(tmp_path):
    ipc = tmp_path / "ipc"
    ipc.mkdir(mode=0o700)
    modules = tmp_path / "modules"
    std = modules / "std_msgs"
    std.mkdir(parents=True)
    (std / "__init__.py").touch()
    (std / "msg.py").write_text("class Float32MultiArray: pass\n")
    (modules / "rospy.py").write_text("""
import signal
import os
from types import SimpleNamespace
from unittest.mock import Mock
from pathlib import Path

def init_node(name, *, anonymous, disable_rosout, disable_rostime):
    assert name == "panda_deployment_state_reader"
    assert anonymous and disable_rosout and disable_rostime

def on_shutdown(callback):
    signal.signal(signal.SIGINT, lambda *_: callback())

def is_shutdown():
    return False

class Subscriber:
    def __init__(self, topic, msg_type, callback, queue_size):
        assert topic == "/robot_cur_pose" and msg_type.__name__ == "Float32MultiArray"
        assert queue_size == 1
        for _ in range(2):
            callback(SimpleNamespace(data=[0.42, -0.03, 0.31, 0, 0, 1.25, 0.07]))

    def get_num_connections(self):
        return int(not Path(os.environ["MOCK_ROS_DISCONNECT_FLAG"]).exists())

    def unregister(self):
        print("unregistered", flush=True)
""".lstrip())
    flag = tmp_path / "disconnect"
    env = {**os.environ, "PYTHONPATH": str(modules), "MOCK_ROS_DISCONNECT_FLAG": str(flag)}
    python = os.environ.get("PANDA_ROS_TEST_PYTHON", sys.executable)
    command = [python, "-B", str(ROOT / "scripts" / "ros_state_reader.py"), "--state-dir", str(ipc)]

    def wait_for(process, predicate):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and process.poll() is None:
            try:
                state = read_snapshot(ipc)
            except FileNotFoundError:
                pass
            else:
                if predicate(state):
                    return state
            time.sleep(0.01)
        pytest.fail("reader did not publish the expected snapshot")

    with subprocess.Popen(command, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as proc:
        try:
            state = wait_for(proc, lambda s: s["sequence"] == 2)
            result = subprocess.run([*command, "--inspect"], check=True, text=True, capture_output=True)
            inspected = json.loads(result.stdout)
            assert inspected["raw_pose7"] == POSE
            assert inspected["sequence"] == 2 and inspected["state_age_ms"] >= 0
            flag.touch()
            wait_for(proc, lambda s: s["reader_status"] == "disconnected")
            proc.send_signal(signal.SIGINT)
            stdout, stderr = proc.communicate(timeout=5)
            assert proc.returncode == 0, stderr
            assert "unregistered" in stdout and read_snapshot(ipc)["reader_status"] == "stopped"
        finally:
            if proc.poll() is None:
                proc.kill()
    flag.unlink()
    with subprocess.Popen(command, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as proc:
        try:
            wait_for(proc, lambda s: s["session_id"] != state["session_id"] and s["sequence"] == 2)
        finally:
            proc.kill()
            proc.communicate(timeout=5)
        assert read_snapshot(ipc)["reader_status"] == "exited"
        if Path("/proc/self/stat").is_file():
            # Simulate the replacement Reader taking the lock before publishing waiting.
            with (ipc / "reader.lock").open("r+b") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                assert read_snapshot(ipc)["reader_status"] == "exited"


def test_task_results_skip_malformed_and_foreign_messages():
    from collections import deque
    from panda_deployment.control_protocol import MotionResult, encode

    session = "a" * 32
    results = deque(["{", encode(MotionResult("b" * 32, 5, 1, "completed")),
                     encode(MotionResult(session, 4, 2, "completed")),
                     encode(MotionResult(session, 5, 3, "stopped", "local_stop")), "next"])
    matching = ros_state_reader.session_results(results, session)
    assert next(matching).command_sequence == 4
    assert next(matching).reason == "local_stop"
    assert list(results) == ["next"]


@pytest.mark.parametrize("task", [None, "panda-push-cube-v3", REACH_TASK, "panda-push-cube-lab-v3"])
def test_task_sender_requires_hardware_policy(task):
    policy = dict(task=task, sample_ns=10, action_ready_monotonic_ns=10, execution_mode="inference_only",
                  source="native_sac", action_valid=True, observation_valid=True)
    assert not ros_state_reader.fresh_task_decision(policy, 10)
    assert ros_state_reader.fresh_task_decision(dict(policy, task="panda-reach-lab-v3"), 10)
