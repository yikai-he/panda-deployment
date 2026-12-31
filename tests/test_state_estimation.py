import json
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

from panda_deployment.perception.interfaces import ObjectPoseEstimate, RGBDFrame, TrackingStatus
from panda_deployment.perception.kalman import KalmanSettings
from panda_deployment.perception.segmenter import Segmentation
from panda_deployment.perception.state_estimation import LOG_NAME, ShadowPositionEstimator, open_shadow_log
from panda_deployment.robot_state import LatestStateWriter
from tools import evaluate_state_estimation, validate_lab_perception
from legacy import live_perception, replay_perception


ROOT = Path(__file__).resolve().parents[1]
SHADOW = ROOT / "legacy" / "configs" / "state_estimation_shadow.yaml"
CAMERA_FRAME = "camera_color_optical_frame"
STAGING = (
    (TrackingStatus.REGISTERED, 0.02), (TrackingStatus.TRACKED, 0.30),
    (TrackingStatus.TRACKING_FAILED, None), (TrackingStatus.DETECTION_FAILED, None),
    (TrackingStatus.REREGISTERED, 0.15), (TrackingStatus.TRACKED, 0.1501),
    (TrackingStatus.TRACKED, 0.1502), (TrackingStatus.REGISTERED, 0.04),
)


def frame(number, *, epoch=0, frame_id=CAMERA_FRAME, recorded=True):
    stamp = 1_000_000_000 + 40_000_000 * number
    return RGBDFrame(np.zeros((8, 8, 3), np.uint8), np.ones((8, 8), np.float32),
                     np.eye(3, dtype=np.float32), number, stamp if recorded else None, frame_id,
                     acquisition_monotonic_ns=stamp + 20_000_000_000, stream_epoch=epoch)


def pose_for(frame_, status, x):
    pose = None
    if x is not None:
        pose = np.eye(4, dtype=np.float32)
        pose[:3, 3] = [x, 0.0, 0.8]
    return ObjectPoseEstimate("red_cube", frame_.timestamp_ns, frame_.frame_id, pose,
                              pose is not None, status, frame_.frame_number,
                              failure_reason="mock perception rejected" if pose is None else None)


def test_shadow_uses_one_clock_and_resets_at_boundaries_without_touching_raw_pose():
    shadow = ShadowPositionEstimator(KalmanSettings(), live=True)
    first = frame(0, recorded=False)
    pose = pose_for(first, TrackingStatus.REGISTERED, 0.05)
    original = pose.T_frame_object.copy()
    result = shadow.process(first, pose)
    assert result["timestamp_ns"] == first.acquisition_monotonic_ns
    assert result["source"] == "measurement"
    assert "rotation" not in result and pose.valid
    np.testing.assert_array_equal(pose.T_frame_object, original)
    same = frame(1, recorded=False)
    out = shadow.process(same, pose_for(same, TrackingStatus.TRACKED, 0.4))
    assert out["raw_pose_valid"] and out["measurement_status"] == "gate_rejected"
    switched = frame(2, epoch=1, recorded=False)
    out = shadow.process(switched, pose_for(switched, TrackingStatus.TRACKING_FAILED, None))
    assert out["position_m"] is None and out["reset_reason"] == "stream_changed"
    assert out["measurement_status"] == "perception_rejected" and out["last_measurement_timestamp_ns"] is None
    out = shadow.process(switched, pose_for(switched, TrackingStatus.REREGISTERED, 0.5))
    assert out["reason"] == "duplicate_timestamp"
    new_frame = frame(0, epoch=1, frame_id="other_camera", recorded=False)
    assert shadow.process(new_frame, pose_for(new_frame, TrackingStatus.REGISTERED, 0.5))["trusted"]
    shadow.reset()
    out = shadow.process(new_frame, pose_for(new_frame, TrackingStatus.TRACKING_FAILED, None))
    assert out["reset_reason"] == "stream_started" and out["position_m"] is None
    replay = ShadowPositionEstimator(KalmanSettings(), live=False)
    out = replay.process(first, pose)
    assert out["reason"] == "missing_timestamp" and out["timestamp_source"] == "recorded_capture_ns"
    timed = frame(1)
    assert replay.process(timed, pose_for(timed, TrackingStatus.REGISTERED, 0.05))["timestamp_ns"] == timed.timestamp_ns


def read_log(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def actor_fields(log):
    keys = ("observation", "action", "observation_valid", "action_valid", "failure_code",
            "failure_reason", "history_reset_reason", "T_policy_world_object")
    return [{key: row["policy"][key] for key in keys} for row in log]


@pytest.fixture
def mock_models(monkeypatch):
    calls = []

    def build_pipeline(*_args, **_kwargs):
        pipeline = SimpleNamespace(estimator=None, last_diagnostics={})

        def process(frame_):
            calls.append(frame_.frame_number)
            return pose_for(frame_, *STAGING[frame_.frame_number])

        pipeline.process_frame = process
        return pipeline

    monkeypatch.setattr(replay_perception, "build_pipeline", build_pipeline)
    monkeypatch.setattr(live_perception, "build_pipeline", build_pipeline)
    return calls


def policy_config(tmp_path, *, state_directory=None):
    pytest.importorskip("torch")
    artifact = ROOT / "artifacts" / "panda-push-cube-1000448"
    if not artifact.is_dir():
        pytest.skip("real CPU actor artifact unavailable")
    template = "policy_push_cube_smoke.yaml" if state_directory is None else "policy_push_cube_ros_smoke.yaml"
    config = yaml.safe_load((ROOT / "legacy" / "configs" / template).read_text())
    config["artifact"] = str(artifact)
    if state_directory is not None:
        config["robot_state"]["ipc_directory"] = str(state_directory)
    path = tmp_path / template
    path.write_text(yaml.safe_dump(config))
    return path


def test_replay_shadow_and_explicit_disabled_match_raw_cpu_policy(tmp_path, mock_models):
    policy_path = policy_config(tmp_path)
    episode = tmp_path / "episode"
    (episode / "rgb").mkdir(parents=True)
    (episode / "depth").mkdir()
    timestamps = {}
    for i in range(len(STAGING)):
        sample = frame(i)
        timestamps[str(i)] = sample.timestamp_ns
        assert cv2.imwrite(str(episode / "rgb" / f"{i}.png"), sample.rgb)
        assert cv2.imwrite(str(episode / "depth" / f"{i}.png"), np.full((8, 8), 800, dtype=np.uint16))
    (episode / "camera.json").write_text(json.dumps({"K": np.eye(3).tolist(), "depth_scale": 0.001,
                                                      "timestamps_ns": timestamps, "frame_id": CAMERA_FRAME}))
    disabled_config = tmp_path / "disabled.yaml"
    disabled_config.write_text("mode: disabled\n")
    outputs = []
    for name, config in [("omitted", None), ("disabled", disabled_config), ("shadow", SHADOW)]:
        output = tmp_path / name
        args = ["--config", str(ROOT / "legacy/configs/perception.yaml"), "--input", str(episode),
                "--output", str(output), "--policy-config", str(policy_path)]
        if config is not None:
            args.extend(("--state-estimation-config", str(config)))
        assert replay_perception.main(args) == 0
        outputs.append(output)
    baseline, disabled, shadow = outputs
    assert not (baseline / LOG_NAME).exists() and not (disabled / LOG_NAME).exists()
    expected = actor_fields(read_log(baseline / "policy_results.jsonl"))
    assert expected[2]["failure_code"] == "invalid_pose" and expected[4]["history_reset_reason"] == "reregistered"
    assert expected[1]["action_valid"]
    for output in (disabled, shadow):
        assert actor_fields(read_log(output / "policy_results.jsonl")) == expected
        np.testing.assert_array_equal(np.load(output / "poses.npy"), np.load(baseline / "poses.npy"))
    diagnostic = read_log(shadow / LOG_NAME)
    assert [row["frame_number"] for row in diagnostic] == list(range(len(STAGING)))
    assert diagnostic[1]["measurement_status"] == "gate_rejected"
    assert diagnostic[2]["measurement_status"] == "perception_rejected"
    assert diagnostic[4]["reset_reason"] == "registration"
    assert mock_models == list(range(len(STAGING))) * 3


def test_live_shadow_preserves_ros_policy_values_failures_and_history(tmp_path, monkeypatch, mock_models):
    ipc = tmp_path / "ipc"
    ipc.mkdir(mode=0o700)
    policy_path = policy_config(tmp_path, state_directory=ipc)
    clock = [0]
    monkeypatch.setattr(time, "monotonic_ns", lambda: clock[0])
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: object())

    class ScriptedSource:
        dropped_frames = 0

        def __init__(self, backend, **_options):
            self.backend = backend

        def start(self):
            return True

        def __iter__(self):
            with LatestStateWriter(ipc) as writer:
                for i in range(len(STAGING)):
                    sample = frame(i, epoch=int(i == len(STAGING) - 1), recorded=False)
                    clock[0] = sample.acquisition_monotonic_ns + 5_000_000
                    width = -0.01 if i == 5 else 0.080
                    writer.receive([0.45, 0, 0.36, 0, 0, 1.57, width])
                    yield sample

        def close(self):
            pass

    monkeypatch.setattr(live_perception, "LiveFrameSource", ScriptedSource)
    for name in ("old", "shadow"):
        args = ["--config", str(ROOT / "legacy/configs/perception.yaml"), "--backend", "mock:camera",
                "--output", str(tmp_path / name), "--policy-config", str(policy_path)]
        if name == "shadow":
            args.extend(("--state-estimation-config", str(SHADOW)))
        assert live_perception.main(args) == 0
    baseline = actor_fields(read_log(tmp_path / "old" / "live_results.jsonl"))
    assert baseline[0]["action_valid"] and baseline[2]["failure_code"] == "invalid_pose"
    assert baseline[5]["failure_code"] == "robot_state_invalid"
    assert baseline[6]["action_valid"] and baseline[6]["history_reset_reason"] == "robot_state_invalid"
    assert baseline[6]["observation"][:18] == baseline[6]["observation"][18:36]
    assert baseline[7]["history_reset_reason"] == "stream_changed"
    assert actor_fields(read_log(tmp_path / "shadow" / "live_results.jsonl")) == baseline
    assert not (tmp_path / "old" / LOG_NAME).exists()
    diagnostic = read_log(tmp_path / "shadow" / LOG_NAME)
    assert diagnostic[1]["timestamp_source"] == "host_acquisition_monotonic_ns"
    assert diagnostic[1]["measurement_status"] == "gate_rejected"
    assert diagnostic[7]["reset_reason"] == "stream_changed"
    samples = evaluate_state_estimation.read_samples(tmp_path / "shadow" / LOG_NAME)
    assert samples[1].position is not None and samples[2].position is None
    assert samples[7].stream[1] == 1 and samples[1].stamp == frame(1).acquisition_monotonic_ns
    assert mock_models == list(range(len(STAGING))) * 2


def test_shadow_log_and_replay_outputs_cannot_be_overwritten(tmp_path):
    path = tmp_path / "poses.csv"
    path.write_text("previous footage")
    with pytest.raises(FileExistsError, match="requires fresh outputs"), open_shadow_log(SHADOW, tmp_path, live=False):
        pytest.fail("overwrote a previous replay output")
    assert path.read_text() == "previous footage"
    path = tmp_path / LOG_NAME
    path.write_text("previous diagnostics")
    with pytest.raises(FileExistsError), open_shadow_log(SHADOW, tmp_path, live=True):
        pytest.fail("overwrote existing diagnostics")
    assert path.read_text() == "previous diagnostics"


def test_lab_validator_forwards_the_optional_config_to_replay(tmp_path, monkeypatch):
    config = yaml.safe_load((ROOT / "legacy/configs/perception_lab_4090.yaml").read_text())
    for path in ("estimater.py", "cube.obj", "yolo.pt"):
        (tmp_path / path).write_text("mock asset")
    config["models"].update(foundationpose_repository=str(tmp_path), mesh=str(tmp_path / "cube.obj"),
                            yolo_weights=str(tmp_path / "yolo.pt"))
    config_path = tmp_path / "lab.yaml"
    config_path.write_text(yaml.safe_dump(config))
    monkeypatch.setattr(validate_lab_perception, "foundationpose_model_files", lambda *_: ())
    monkeypatch.setattr(validate_lab_perception, "check_gpu", lambda *_: None)
    monkeypatch.setattr(validate_lab_perception, "prepare_episode", lambda *_a, **_kw: tmp_path)
    monkeypatch.setitem(sys.modules, "torch", SimpleNamespace(cuda=SimpleNamespace(empty_cache=lambda: None)))
    monkeypatch.setitem(sys.modules, "trimesh", SimpleNamespace(load=lambda *_a, **_kw: SimpleNamespace(
        is_empty=False, extents=np.full(3, 0.04),
    )))

    class RecordedSource:
        ids = ["0"]

        def __iter__(self):
            yield frame(0)

    monkeypatch.setattr(validate_lab_perception, "RecordedSequenceSource", lambda *_a, **_kw: RecordedSource())
    monkeypatch.setattr(validate_lab_perception, "build_segmenter", lambda _: SimpleNamespace(
        detect=lambda f: Segmentation(np.ones_like(f.depth_m, dtype=bool), 0.9),
    ))
    commands = []

    def replay_child(command, **_kwargs):
        commands.append(command)
        output = Path(command[command.index("--output") + 1])
        output.mkdir()
        (output / "metrics.json").write_text(json.dumps({
            "frames": 1, "first_successful_registration": 0, "events": {"tracked": 1},
        }))

    monkeypatch.setattr(validate_lab_perception.subprocess, "run", replay_child)
    args = SimpleNamespace(config=config_path, input=tmp_path, preflight_only=False,
                           save_visualization=False, policy_config=None, state_estimation_config=None)
    for name in ("default", "shadow"):
        args.state_estimation_config = SHADOW if name == "shadow" else None
        output = tmp_path / name
        output.mkdir()
        validate_lab_perception.validate(args, output, None)
    assert "--state-estimation-config" not in commands[0]
    assert commands[1][-2:] == ["--state-estimation-config", str(SHADOW)]
