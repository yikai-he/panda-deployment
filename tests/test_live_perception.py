import json
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import yaml

from legacy import inference
from panda_deployment.perception import runtime
from panda_deployment.perception.interfaces import RGBDFrame
from panda_deployment.perception.segmenter import Segmentation
from legacy import live_perception


class MockSegmenter:
    def __init__(self, *_args, **_kwargs):
        pass

    def detect(self, frame):
        return Segmentation(np.ones_like(frame.depth_m, dtype=bool), 0.9)


class MockEstimator:
    def __init__(self, _config):
        pass

    def register(self, _frame, _mask):
        pose = np.eye(4, dtype=np.float32)
        pose[2, 3] = 1.0
        return pose

    def track(self, _frame):
        raise AssertionError("the first frame must register")


class SilentCamera:
    stopped = False

    def start(self):
        pass

    def read(self, _timeout_s):
        return None

    def stop(self):
        self.stopped = True


def test_live_cli_writes_first_frame_with_mock_camera_and_models(tmp_path, monkeypatch):
    monkeypatch.setattr(runtime, "YoloSegmenter", MockSegmenter)
    monkeypatch.setattr(runtime, "FoundationPoseEstimator", MockEstimator)

    def unexpected_render(*_args, **_kwargs):
        pytest.fail("headless perception rendered an image")

    monkeypatch.setattr(live_perception, "draw_live_pose_view", unexpected_render)
    config = Path(__file__).resolve().parents[1] / "legacy" / "configs" / "perception.yaml"
    frame = RGBDFrame(
        np.zeros((10, 10, 3), np.uint8), np.ones((10, 10), np.float32),
        np.array([[100, 0, 5], [0, 100, 5], [0, 0, 1]], np.float32),
        7, None, "color_optical_frame", stream_epoch=5,
    )
    camera = PreviewCamera(frame)
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: camera)
    output = tmp_path / "output"
    assert live_perception.main([
        "--config", str(config), "--backend", "mock:camera",
        "--output", str(output), "--max-frames", "1",
    ]) == 0
    assert camera.stopped
    record = json.loads((output / "live_results.jsonl").read_text())
    metrics = json.loads((output / "live_metrics.json").read_text())
    assert record["frame_number"] == 7
    assert record["valid"] and record["status"] == "registered"
    assert record["stream_epoch"] == 5
    assert record["frame_age_at_inference_start_ms"] >= 0
    assert metrics["processed_frames"] == metrics["valid_frames"] == 1
    assert metrics["mean_inference_ms"] == record["inference_ms"]
    assert metrics["fatal_error"] is None
    assert "video" not in metrics and "video_frame_index" not in record


def test_live_cli_serializes_no_frame_timeout_and_stops_source(tmp_path, monkeypatch):
    camera = SilentCamera()
    monkeypatch.setattr(live_perception, "load_backend", lambda *_args: camera)
    monkeypatch.setattr(runtime, "YoloSegmenter", MockSegmenter)
    monkeypatch.setattr(runtime, "FoundationPoseEstimator", MockEstimator)
    template = Path(__file__).resolve().parents[1] / "legacy" / "configs" / "perception.yaml"
    config = yaml.safe_load(template.read_text())
    config["live"]["source"]["no_frame_timeout_s"] = 0.05
    config_path = tmp_path / "perception.yaml"
    config_path.write_text(yaml.safe_dump(config), encoding="utf-8")
    output = tmp_path / "output"
    assert live_perception.main([
        "--config", str(config_path), "--backend", "mock:camera",
        "--output", str(output),
    ]) == 1
    metrics = json.loads((output / "live_metrics.json").read_text())
    assert metrics["processed_frames"] == 0
    assert metrics["mean_inference_ms"] is None
    assert "no RGB-D frame" in metrics["fatal_error"]
    assert camera.stopped


class PreviewCamera(SilentCamera):
    def __init__(self, frame=None):
        self.started = threading.Event()
        self.frame = frame

    def start(self):
        self.started.set()

    def read(self, _timeout_s):
        frame, self.frame = self.frame, None
        return frame


@pytest.fixture
def preview_cli(tmp_path, monkeypatch):
    template = Path(__file__).resolve().parents[1] / "legacy" / "configs" / "perception.yaml"
    config = yaml.safe_load(template.read_text())
    config["live"]["source"]["no_frame_timeout_s"] = 0.5
    config_path = tmp_path / "perception.yaml"
    config_path.write_text(yaml.safe_dump(config))
    args = ["--config", str(config_path),
            "--backend", "mock:camera", "--output", str(tmp_path), "--show"]
    monkeypatch.setattr(runtime, "YoloSegmenter", MockSegmenter)
    monkeypatch.setattr(runtime, "FoundationPoseEstimator", MockEstimator)
    monkeypatch.setattr(live_perception, "_check_gui", lambda _cv: None)
    mesh = SimpleNamespace(bounds=[[-0.02] * 3, [0.02] * 3])
    monkeypatch.setitem(sys.modules, "trimesh", SimpleNamespace(load=lambda *_a, **_kw: mesh))
    window = SimpleNamespace(images=[], closed=[])
    monkeypatch.setattr(cv2, "namedWindow", lambda *_: None)
    monkeypatch.setattr(cv2, "imshow", lambda _title, image: window.images.append(image))
    monkeypatch.setattr(cv2, "destroyWindow", window.closed.append)
    return args, window


@pytest.mark.parametrize("exit_action", ["q", "escape", "closed", "closed_error"])
def test_preview_exits_while_camera_waits_without_a_frame(preview_cli, tmp_path, monkeypatch, exit_action):
    args, window = preview_cli
    camera = PreviewCamera()
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: camera)

    def wait_key(delay):
        assert threading.current_thread() is threading.main_thread() and delay == 1
        return {"q": ord("Q"), "escape": 27}.get(exit_action, -1) if camera.started.is_set() else -1

    def window_property(*_):
        if camera.started.is_set():
            if exit_action == "closed_error":
                raise cv2.error("NULL guiReceiver")
            if exit_action == "closed":
                return 0
        return 1

    monkeypatch.setattr(cv2, "waitKey", wait_key)
    monkeypatch.setattr(cv2, "getWindowProperty", window_property)
    assert live_perception.main(args) == 0
    assert camera.started.is_set() and camera.stopped and len(window.closed) == 1
    metrics = json.loads((tmp_path / "live_metrics.json").read_text())
    assert metrics["processed_frames"] == 0 and metrics["fatal_error"] is None


@pytest.mark.parametrize(("stop", "shape"), [
    ("max_frames", (480, 640)), ("q", (480, 640)), ("ctrl_c", (480, 640)), ("max_frames", (720, 1280)),
])
def test_preview_and_video_run_together_and_log_the_processed_pose(preview_cli, tmp_path, monkeypatch, stop, shape):
    args, window = preview_cli
    height, width = shape
    center_x, center_y = width // 2, height // 2
    frame = RGBDFrame(
        np.zeros((*shape, 3), np.uint8), np.ones(shape, np.float32),
        np.array([[450, 0, center_x - 0.5], [0, 420, center_y - 0.5], [0, 0, 1]], np.float32),
        7, None, "camera",
    )
    camera = PreviewCamera(frame)
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: camera)

    def detect(_self, frame):
        mask = np.zeros_like(frame.depth_m, dtype=bool)
        mask[center_y - 20:center_y + 20, center_x - 20:center_x + 20] = True
        return Segmentation(mask, 0.9)

    monkeypatch.setattr(MockSegmenter, "detect", detect)
    monkeypatch.setattr(cv2, "getWindowProperty", lambda *_: 1)

    def wait_key(_delay):
        if len(window.images) == 2:
            if stop == "q":
                return ord("q")
            if stop == "ctrl_c":
                raise KeyboardInterrupt
        return -1

    monkeypatch.setattr(cv2, "waitKey", wait_key)
    videos, released, rendered = [], [], []
    render_pose = live_perception.draw_live_pose_view

    def render(*args, **kwargs):
        image = render_pose(*args, **kwargs)
        rendered.append(image)
        return image

    def writer(_path, _fourcc, fps, size):
        assert fps == 10.0 and size == (width, height + 120)
        return SimpleNamespace(isOpened=lambda: True, write=videos.append,
                               release=lambda: released.append(True))

    monkeypatch.setattr(live_perception, "draw_live_pose_view", render)
    monkeypatch.setattr(cv2, "VideoWriter", writer)
    limit = ["--max-frames", "1"] if stop == "max_frames" else []
    assert live_perception.main([*args, "--save-visualization", *limit]) == 0
    assert camera.stopped and len(window.closed) == len(released) == len(videos) == 1
    assert len(window.images) == 2 and window.images[-1].shape[0] > frame.rgb.shape[0]
    assert np.any(window.images[-1][:height, center_x - 20:center_x + 20] != 0)
    assert len(rendered) == 1 and window.images[-1] is videos[0] is rendered[0]
    record = json.loads((tmp_path / "live_results.jsonl").read_text())
    assert record["frame_number"] == 7 and record["status"] == "registered"
    assert record["video_frame_index"] == 0
    metrics = json.loads((tmp_path / "live_metrics.json").read_text())
    assert metrics["interrupted"] == (stop == "ctrl_c")
    assert metrics["fatal_error"] is None and metrics["video"]["frames_written"] == 1


def test_preview_reports_headless_opencv_before_opening_camera(tmp_path, monkeypatch, capsys):
    camera = PreviewCamera()
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: camera)
    monkeypatch.setattr(cv2, "getBuildInformation", lambda: "  GUI: NONE\n")
    monkeypatch.setitem(sys.modules, "trimesh", SimpleNamespace())
    config = Path(__file__).resolve().parents[1] / "legacy" / "configs" / "perception.yaml"
    assert live_perception.main([
        "--config", str(config), "--backend", "mock:camera", "--output", str(tmp_path), "--show",
    ]) == 1
    assert not camera.started.is_set()
    assert "OpenCV GUI unavailable" in capsys.readouterr().err


class PacedCamera(PreviewCamera):
    """Publish the next synthetic acquisition only after its predecessor is consumed."""

    def __init__(self, frames):
        super().__init__()
        self.frames = iter(frames)
        self.ready = threading.Semaphore(1)

    def read(self, timeout_s):
        if self.ready.acquire(timeout=timeout_s):
            return next(self.frames)
        return None


@pytest.mark.parametrize("show", [False, True])
def test_recording_roundtrips_all_processed_frames_even_when_preview_skips(preview_cli, tmp_path, monkeypatch, show):
    args, window = preview_cli
    height, width = 241, 321
    values = (20, 45, 70)
    frame_numbers = (7, 11, 18)
    timestamps = (10_000, 60_000, 90_000)
    K = np.array([[330, 0, 160], [0, 330, 120], [0, 0, 1]], dtype=np.float32)
    camera = PacedCamera([
        RGBDFrame(np.full((height, width, 3), value, np.uint8), np.ones((height, width), np.float32),
                  K, number, stamp, "camera")
        for value, number, stamp in zip(values, frame_numbers, timestamps, strict=True)
    ])
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: camera)
    process_frame = live_perception.process_frame_timed

    def paced_process(*args, **kwargs):
        output = process_frame(*args, **kwargs)
        camera.ready.release()
        return output

    def detect(_self, frame):
        if frame.frame_number == frame_numbers[1]:
            return None
        mask = np.zeros_like(frame.depth_m, dtype=bool)
        mask[111:130, 151:170] = True
        return Segmentation(mask, 0.9)

    monkeypatch.setattr(MockSegmenter, "detect", detect)
    monkeypatch.setattr(live_perception, "process_frame_timed", paced_process)
    if show:
        preview_run = live_perception._LivePreview.run

        def delayed_display(preview, session):
            session.result(timeout=3)
            preview_run(preview, session)

        monkeypatch.setattr(live_perception._LivePreview, "run", delayed_display)
        monkeypatch.setattr(cv2, "getWindowProperty", lambda *_: 1)
        monkeypatch.setattr(cv2, "waitKey", lambda _: -1)
    else:
        args = [arg for arg in args if arg != "--show"]

    policy_config = Path(__file__).resolve().parents[1] / "legacy" / "configs" / "policy_push_cube_smoke.yaml"
    policy_options = yaml.safe_load(policy_config.read_text())
    policy_options["calibration"]["camera_frame"] = "camera"
    policy_options["max_frame_age_s"] = 5
    policy_path = tmp_path / "policy.yaml"
    policy_path.write_text(yaml.safe_dump(policy_options))
    monkeypatch.setattr(inference, "CubePolicy", lambda _path, **_kwargs: SimpleNamespace(
        metadata={"model_sha256": "mock"}, act=lambda _obs: np.array([0.125, -0.5, 0.75, -1.0]),
    ))
    hud_lines = []
    put_text = cv2.putText

    def capture_hud(image, text, *args, **kwargs):
        hud_lines.append(text)
        return put_text(image, text, *args, **kwargs)

    monkeypatch.setattr(cv2, "putText", capture_hud)
    video_path = tmp_path / "live_tracking.mp4"
    assert live_perception.main([
        *args, "--save-visualization", "--video-fps", "17.5", "--max-frames", "3",
        "--policy-config", str(policy_path),
    ]) == 0
    assert camera.stopped
    assert len(window.images) == (2 if show else 0)
    logs = [json.loads(line) for line in (tmp_path / "live_results.jsonl").read_text().splitlines()]
    assert [entry["video_frame_index"] for entry in logs] == [0, 1, 2]
    assert [entry["frame_number"] for entry in logs] == list(frame_numbers)
    assert [entry["timestamp_ns"] for entry in logs] == list(timestamps)
    assert [entry["status"] for entry in logs] == ["registered", "tracking_failed", "reregistered"]
    assert [record["policy"]["action_valid"] for record in logs] == [True, False, True]
    assert logs[1]["policy"]["action"] is None
    assert len(logs[0]["policy"]["observation"]) == 39
    assert [line for line in hud_lines if line.startswith("Action")] == [
        "Action  X: +0.125   Y: -0.500   Z: +0.750   Gripper: -1.000",
        "Action unavailable",
        "Action  X: +0.125   Y: -0.500   Z: +0.750   Gripper: -1.000",
    ]
    metrics = json.loads((tmp_path / "live_metrics.json").read_text())
    assert metrics["video"] == dict(file=video_path.name, fourcc="mp4v", playback_fps=17.5,
                                    frames_written=3, width=520, height=450)

    capture = cv2.VideoCapture(str(video_path))
    try:
        assert capture.isOpened()
        assert capture.get(cv2.CAP_PROP_FPS) == pytest.approx(17.5)
        for value, entry in zip(values, logs, strict=True):
            ok, image = capture.read()
            assert ok and image.shape == (450, 520, 3)
            rgb_region = image[:height, :width]
            assert abs(float(np.median(rgb_region)) - value) < 6
            colors = np.count_nonzero(np.ptp(rgb_region, axis=2) > 25)
            assert (colors > 20) == entry["valid"]
            assert image[height + 120:].max() > 200  # HUD text in the encoded frame
        assert not capture.read()[0]
    finally:
        capture.release()


@pytest.mark.parametrize("failure", ["open", "write"])
def test_recording_failure_releases_camera_writer_and_preview(preview_cli, tmp_path, monkeypatch, failure):
    args, window = preview_cli
    frame = RGBDFrame(np.zeros((80, 96, 3), np.uint8), np.ones((80, 96), np.float32),
                      np.array([[100, 0, 47.5], [0, 100, 39.5], [0, 0, 1.0]]), 7, None, "camera")
    camera = PreviewCamera(frame)
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: camera)
    monkeypatch.setattr(cv2, "getWindowProperty", lambda *_: 1)
    monkeypatch.setattr(cv2, "waitKey", lambda _: -1)
    releases = []

    def write(_image):
        raise cv2.error("simulated encoder failure")

    monkeypatch.setattr(cv2, "VideoWriter", lambda *_: SimpleNamespace(
        isOpened=lambda: failure != "open", write=write, release=lambda: releases.append(True),
    ))
    assert live_perception.main([*args, "--save-visualization"]) == 1
    assert camera.stopped and len(window.closed) == len(releases) == 1
    record = json.loads((tmp_path / "live_results.jsonl").read_text())
    assert record["frame_number"] == 7 and record["video_frame_index"] is None
    metrics = json.loads((tmp_path / "live_metrics.json").read_text())
    assert metrics["video"]["frames_written"] == 0
    assert ("could not open" if failure == "open" else "simulated encoder failure") in metrics["fatal_error"]


def test_refuses_to_overwrite_a_previous_live_recording(preview_cli, tmp_path, monkeypatch):
    args, window = preview_cli
    existing = tmp_path / "live_tracking.mp4"
    existing.write_bytes(b"previous recording")
    camera = PreviewCamera()
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: camera)
    assert live_perception.main([*args, "--save-visualization"]) == 1
    assert existing.read_bytes() == b"previous recording"
    assert not camera.started.is_set() and not window.images


def test_preview_only_renders_pose_without_opening_a_writer(preview_cli, tmp_path, monkeypatch):
    args, window = preview_cli
    frame = RGBDFrame(np.zeros((80, 96, 3), np.uint8), np.ones((80, 96), np.float32),
                      np.array([[200, 0, 47.5], [0, 200, 39.5], [0, 0, 1.0]]), 7, None, "camera")
    camera = PreviewCamera(frame)
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: camera)
    monkeypatch.setattr(cv2, "getWindowProperty", lambda *_: 1)
    monkeypatch.setattr(cv2, "waitKey", lambda _: -1)

    def unexpected_writer(*_args):
        pytest.fail("preview-only mode opened a video writer")

    monkeypatch.setattr(cv2, "VideoWriter", unexpected_writer)
    assert live_perception.main([*args, "--max-frames", "1"]) == 0
    assert camera.stopped and len(window.images) == 2
    assert np.any(window.images[-1][:80, :96])
    metrics = json.loads((tmp_path / "live_metrics.json").read_text())
    assert "video" not in metrics


def test_ros_policy_hud_and_video_share_state_and_action(preview_cli, tmp_path, monkeypatch):
    from panda_deployment.robot_state import LatestStateWriter

    args, window = preview_cli
    height, width = 241, 321
    K = np.array([[330, 0, 160], [0, 330, 120], [0, 0, 1]], dtype=np.float32)
    camera = PacedCamera([
        RGBDFrame(np.zeros((height, width, 3), np.uint8), np.ones((height, width), np.float32),
                  K, i, 100 + i, "camera")
        for i in (0, 1)
    ])
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: camera)

    def detect(_self, frame):
        mask = np.zeros_like(frame.depth_m, dtype=bool)
        mask[111:130, 151:170] = True
        return Segmentation(mask, 0.9)

    monkeypatch.setattr(MockSegmenter, "detect", detect)
    monkeypatch.setattr(MockEstimator, "track", lambda self, frame: self.register(frame, None))
    valid_action = [0.1, 0.2, 0.3, -0.5]
    monkeypatch.setattr(inference, "CubePolicy", lambda _path, **_kwargs: SimpleNamespace(
        metadata={"model_sha256": "mock"}, act=lambda _obs: np.array(valid_action, dtype=np.float32),
    ))
    ipc = tmp_path / "ipc"
    ipc.mkdir(mode=0o700)
    template = Path(__file__).resolve().parents[1] / "legacy" / "configs" / "policy_push_cube_ros_smoke.yaml"
    policy_config = yaml.safe_load(template.read_text())
    policy_config["calibration"]["camera_frame"] = "camera"
    policy_config["max_frame_age_s"] = 2
    policy_config["robot_state"].update(ipc_directory=str(ipc), max_age_s=2, max_receive_skew_s=2)
    path = tmp_path / "ros-policy.yaml"
    path.write_text(yaml.safe_dump(policy_config))
    hud_lines = []
    put_text = cv2.putText

    def capture_hud(image, text, *args, **kwargs):
        hud_lines.append(text)
        return put_text(image, text, *args, **kwargs)

    monkeypatch.setattr(cv2, "putText", capture_hud)
    monkeypatch.setattr(cv2, "getWindowProperty", lambda *_: 1)
    monkeypatch.setattr(cv2, "waitKey", lambda _: -1)
    preview_run = live_perception._LivePreview.run

    def delayed_display(preview, future):
        future.result(timeout=3)
        preview_run(preview, future)

    monkeypatch.setattr(live_perception._LivePreview, "run", delayed_display)
    original_process = live_perception.process_frame_timed
    with LatestStateWriter(ipc) as writer:
        def process_and_feed(pipeline, frame, **kwargs):
            result = original_process(pipeline, frame, **kwargs)
            width_m = 0.08 if frame.frame_number == 0 else -0.002
            writer.receive([0.45, 0, 0.36, 0, 0, 1.57, width_m])
            if frame.frame_number == 0:
                camera.ready.release()
            return result

        monkeypatch.setattr(live_perception, "process_frame_timed", process_and_feed)
        assert live_perception.main([
            *args, "--policy-config", str(path), "--max-frames", "2", "--save-visualization",
        ]) == 0

    records = [json.loads(line) for line in (tmp_path / "live_results.jsonl").read_text().splitlines()]
    assert [row["video_frame_index"] for row in records] == [0, 1]
    assert all(row["valid"] for row in records)
    assert records[0]["policy"]["action"] == pytest.approx(valid_action)
    assert records[1]["policy"]["action"] is None
    assert records[1]["policy"]["failure_code"] == "robot_state_invalid"
    assert any("ROS1 state: INVALID" in line for line in hud_lines)
    assert any("UNVERIFIED PROXY" in line for line in hud_lines)
    assert any(line.startswith("Action  X:") for line in hud_lines)
    assert "Action unavailable" in hud_lines
    metrics = json.loads((tmp_path / "live_metrics.json").read_text())
    assert metrics["policy"]["valid_action_ratio"] == 0.5
    assert metrics["policy"]["ros_state"]["received_messages"] == 2
    assert metrics["video"]["frames_written"] == 2 and camera.stopped and window.closed
    capture = cv2.VideoCapture(str(tmp_path / "live_tracking.mp4"))
    try:
        assert capture.read()[0]
        ok, encoded = capture.read()
        assert ok and encoded.shape == window.images[-1].shape and encoded[height + 207:].max() > 200
        assert not capture.read()[0]
    finally:
        capture.release()
