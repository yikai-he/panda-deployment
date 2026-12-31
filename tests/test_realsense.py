import json
import math
import sys
import threading
from collections import deque
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np
import pytest
import yaml

from panda_deployment.perception import realsense, realsense_sdk
from panda_deployment.perception.realsense import create_camera
from panda_deployment.perception.sources import LiveFrameSource
from maintenance import check_realsense_startup
from legacy import live_perception


class Frame:
    def __init__(self, data, *, number=1, ms=40, domain="global_time"):
        self.data, self.number, self.ms, self.domain = data, number, ms, domain

    def get_frame_number(self):
        return self.number

    def get_frame_timestamp_domain(self):
        return self.domain

    def get_timestamp(self):
        return self.ms

    def get_data(self):
        return self.data


class Frames:
    def __init__(self, color, depth):
        self.color, self.depth = color, depth

    def get_color_frame(self):
        return self.color

    def get_depth_frame(self):
        return self.depth


class FakeDevice:
    connected = True

    def __init__(self, serial):
        self.serial = serial
        self.name = "Intel RealSense D455"

    def supports(self, info):
        return info in ("serial_number", "name")

    def get_info(self, info):
        assert self.supports(info)
        return self.serial if info == "serial_number" else self.name

    def is_connected(self):
        return self.connected

    def first_depth_sensor(self):
        return SimpleNamespace(get_depth_scale=lambda: 0.002)


class FakePipeline:
    def __init__(self, devices, intrinsics):
        self.devices, self.intrinsics = devices, intrinsics
        self.depth_profile = self
        self.queue = deque()
        self.started = None
        self.start_error = self.poll_error = None
        self.polled = threading.Event()
        self.started_count = 0
        self.stopped = threading.Event()
        self.stops = 0
        self.extrinsics = SimpleNamespace(rotation=np.eye(3).ravel(order="F"), translation=[0, 0, 0])

    def start(self, config):
        self.started_count += 1
        if self.start_error:
            raise self.start_error
        self.started = config
        return self

    def get_device(self):
        return next(device for device in self.devices if device.serial == self.started.serial)

    def get_stream(self, stream):
        assert stream in ("color", "depth")
        return self if stream == "color" else self.depth_profile

    def as_video_stream_profile(self):
        return self

    def get_intrinsics(self):
        return self.intrinsics

    def get_extrinsics_to(self, depth_profile):
        assert depth_profile is self.depth_profile
        return self.extrinsics

    def fps(self):
        return self.started.streams[0][-1]

    def poll_for_frames(self):
        self.polled.set()
        if self.poll_error:
            raise self.poll_error
        return self.queue.popleft() if self.queue else None

    def stop(self):
        self.stops += 1
        self.stopped.set()


class FakeConfig:
    def __init__(self):
        self.streams = []

    def enable_device(self, serial):
        self.serial = serial

    def enable_stream(self, *stream):
        self.streams.append(stream)

    def resolve(self, pipeline):
        assert pipeline.started_count == 0
        device = next(device for device in pipeline.devices if device.serial == self.serial)
        return SimpleNamespace(get_device=lambda: device)


@pytest.fixture
def fake_rs(monkeypatch):
    monkeypatch.setattr(realsense_sdk, "PathFinder", SimpleNamespace(find_spec=lambda _: None))
    devices = [FakeDevice("one"), FakeDevice("two")]
    intr = SimpleNamespace(width=8, height=6, fx=4.0, fy=4.2, ppx=3.0, ppy=2.0,
                           model="none", coeffs=[0.0] * 5)
    pipeline = FakePipeline(devices, intr)
    pipeline.queue.append(pair(number=0, color_ms=1))
    aligned = Frame(np.full((6, 8), 500, dtype=np.uint16))
    align_inputs = []

    def align(target):
        assert target == "color"

        def process(frames):
            align_inputs.append(frames)
            return Frames(frames.color, aligned)

        return SimpleNamespace(process=process)

    monkeypatch.setitem(sys.modules, "pyrealsense2", SimpleNamespace(
        context=lambda: SimpleNamespace(query_devices=lambda: devices),
        pipeline=lambda _: pipeline, pipeline_wrapper=lambda pipeline: pipeline, config=FakeConfig, align=align,
        stream=SimpleNamespace(color="color", depth="depth"),
        format=SimpleNamespace(rgb8="rgb8", bgr8="bgr8", z16="z16"),
        option=SimpleNamespace(global_time_enabled="global_time_enabled"),
        camera_info=SimpleNamespace(serial_number="serial_number", name="name"),
        timestamp_domain=SimpleNamespace(global_time="global_time", system_time="system_time"),
        distortion=SimpleNamespace(none="none", brown_conrady="brown",
                                   modified_brown_conrady="modified", inverse_brown_conrady="inverse"),
    ))
    return SimpleNamespace(pipeline=pipeline, devices=devices, aligned=aligned,
                           align_inputs=align_inputs, intr=intr)


def camera(**options):
    return create_camera(dict(serial="two", width=8, height=6, fps=15, startup_warmup_frames=1,
                              startup_attempts=1, startup_frame_timeout_s=0.1) | options)


def pair(*, number=1, depth_number=None, domain="global_time", depth_domain=None, color_ms=None, depth_ms=None):
    pixels = np.broadcast_to(np.array([1, 2, 3], np.uint8), (6, 8, 3)).copy()
    color_ms = 40 + (number - 1) * 33 if color_ms is None else color_ms
    depth_ms = color_ms + 1 if depth_ms is None else depth_ms
    return Frames(Frame(pixels, number=number, ms=color_ms, domain=domain),
                  Frame(np.ones((3, 4), dtype=np.uint16), number=number if depth_number is None else depth_number,
                        ms=depth_ms, domain=depth_domain or domain))


@pytest.fixture
def d456_intrinsics():
    return SimpleNamespace(
        width=640, height=480, fx=385.8182067871094, fy=385.24755859375,
        ppx=325.1425476074219, ppy=245.59329223632812, model="inverse",
        coeffs=[-0.05559670180082321, 0.0636698454618454, -0.000687857682351023,
                0.00061279465444386, -0.020271407440304756],
    )


def camera_matrix(intr):
    return np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]], dtype=np.float32)


@pytest.fixture
def startup_log(caplog, monkeypatch):
    monkeypatch.setattr(realsense.log, "handlers", [caplog.handler])
    monkeypatch.setattr(realsense.log, "propagate", False)
    caplog.set_level("INFO", logger=realsense.__name__)
    return caplog


# Output pinhole pixel -> raw sampling pixel from rs2_project_point_to_pixel
# in the pyrealsense2 2.56.5.9235 wheel, using the lab D456 calibration above.
D456_SDK_PIXELS = {
    (0, 0): (3.863220, 2.422760),
    (639, 0): (636.234741, 2.078384),
    (0, 479): (4.536926, 475.640503),
    (639, 479): (635.564331, 475.991455),
    (0, 240): (5.244995, 239.899078),
    (639, 240): (634.826477, 239.901749),
    (320, 0): (320.160950, 2.987747),
    (320, 479): (320.157074, 475.713684),
    (325, 246): (325.0, 246.0),
}


def test_d456_rectification_matches_saved_sdk_pixels(fake_rs, d456_intrinsics):
    intr = d456_intrinsics
    map_x, map_y = realsense._rectification_maps(
        intr, sys.modules["pyrealsense2"].distortion, camera_matrix(intr),
    )
    assert map_x.shape == map_y.shape == (480, 640)
    assert map_x.dtype == map_y.dtype == np.float32
    for (col, row), expected in D456_SDK_PIXELS.items():
        # Tighter than the field tolerance so ordinary Brown-Conrady fails.
        assert math.dist((map_x[row, col], map_y[row, col]), expected) < 0.001


def test_d456_rectification_matches_realsense_sdk(d456_intrinsics):
    rs = pytest.importorskip("pyrealsense2", reason="native SDK projection comparison")
    intr = rs.intrinsics()
    intr.width, intr.height = d456_intrinsics.width, d456_intrinsics.height
    intr.fx, intr.fy = d456_intrinsics.fx, d456_intrinsics.fy
    intr.ppx, intr.ppy = d456_intrinsics.ppx, d456_intrinsics.ppy
    intr.coeffs = d456_intrinsics.coeffs
    intr.model = rs.distortion.inverse_brown_conrady
    map_x, map_y = realsense._rectification_maps(intr, rs.distortion, camera_matrix(intr))
    projection_error = roundtrip_error = 0.0
    for row in range(intr.height):
        for col in range(intr.width):
            ray = [(col - intr.ppx) / intr.fx, (row - intr.ppy) / intr.fy, 1.0]
            raw = [float(map_x[row, col]), float(map_y[row, col])]
            projection_error = max(projection_error, math.dist(raw, rs.rs2_project_point_to_pixel(intr, ray)))
            x, y, z = rs.rs2_deproject_pixel_to_point(intr, raw, 1.0)
            pinhole_pixel = (intr.fx * x / z + intr.ppx, intr.fy * y / z + intr.ppy)
            roundtrip_error = max(roundtrip_error, math.dist(pinhole_pixel, (col, row)))
    assert projection_error < 0.001
    assert roundtrip_error < 0.1


def test_zero_inverse_distortion_skips_remap_and_releases_camera(fake_rs):
    fake_rs.intr.model = "inverse"
    fake_rs.pipeline.queue.append(pair())
    backend = camera()
    with patch.object(cv2, "remap") as remap:
        backend.start()
        try:
            frame = backend.read(0.1)
        finally:
            backend.stop()
    remap.assert_not_called()
    np.testing.assert_array_equal(frame.K, camera_matrix(fake_rs.intr))
    assert frame.rgb[0, 0].tolist() == [1, 2, 3] and frame.depth_m[0, 0] == 1.0
    assert fake_rs.pipeline.stops == 1


def test_default_startup_discards_ten_warmup_pairs_and_keeps_the_session(fake_rs, startup_log):
    fake_rs.pipeline.queue.extend(pair(number=n) for n in range(1, 5))
    fake_rs.pipeline.queue.append(None)
    fake_rs.pipeline.queue.extend(pair(number=n) for n in range(5, 11))
    backend = create_camera({"serial": "two", "width": 8, "height": 6, "fps": 15})
    try:
        backend.start()
        assert len(fake_rs.align_inputs) == 10
        assert fake_rs.pipeline.started_count == 1 and fake_rs.pipeline.stops == 0
        frame = backend.read(0.1)
        assert (frame.frame_number, frame.stream_epoch) == (10, 0)
        assert "startup attempt 1/3 ready: 10 consecutive valid RGB-D frames" in startup_log.text
    finally:
        backend.stop()
    assert fake_rs.pipeline.stops == 1


def test_live_retries_warmup_before_model_load_and_keeps_new_session(fake_rs, tmp_path, monkeypatch, startup_log):
    first = fake_rs.pipeline
    first.queue.clear()
    first.queue.extend([pair(number=100), pair(number=100), pair(number=101)])
    second_intr = SimpleNamespace(**(vars(fake_rs.intr) | {"fx": 5.0}))
    second = FakePipeline(fake_rs.devices, second_intr)
    second.queue.extend(pair(number=n) for n in (1, 2, 3))
    pipelines = iter((first, second))

    def open_pipeline(_context):
        pipeline = next(pipelines)
        if pipeline is second:
            assert first.stops == 1
        return pipeline

    monkeypatch.setattr(sys.modules["pyrealsense2"], "pipeline", open_pipeline)
    backend = camera(startup_warmup_frames=2, startup_attempts=3, startup_retry_delay_s=0.01)
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: backend)

    def build_pipeline(*_):
        assert second.started_count == 1 and second.stops == 0
        assert [f.color.number for f in fake_rs.align_inputs[:4]] == [100, 101, 1, 2]
        return SimpleNamespace(estimator=None)

    def make_record(frame, *_args, **_kwargs):
        assert frame.K[0, 0] == 5
        return dict(frame_number=frame.frame_number, stream_epoch=frame.stream_epoch,
                    recovery_attempted=False, recovery_success=False)

    result = SimpleNamespace(valid=True, status=SimpleNamespace(value="registered"))
    monkeypatch.setattr(live_perception, "build_pipeline", build_pipeline)
    monkeypatch.setattr(live_perception, "process_frame_timed", lambda *_a, **_kw: (result, 0.1, 0.2))
    monkeypatch.setattr(live_perception, "result_record", make_record)
    config = tmp_path / "perception.yaml"
    config.write_text(yaml.safe_dump({"live": {"source": {"startup_timeout_s": 0.01}}}))
    rs = sys.modules["pyrealsense2"]
    with (patch.object(realsense, "_rectification_maps", wraps=realsense._rectification_maps) as build_maps,
          patch.object(rs, "align", wraps=rs.align) as align):
        assert live_perception.main(["--config", str(config), "--backend", "mock:camera",
                                     "--output", str(tmp_path), "--max-frames", "1"]) == 0
    assert build_maps.call_count == align.call_count == 2
    row = json.loads((tmp_path / "live_results.jsonl").read_text())
    assert (row["frame_number"], row["stream_epoch"]) == (3, 1)
    assert first.started_count == first.stops == second.started_count == second.stops == 1
    assert "startup attempt 1/3 timed out" in startup_log.text and "longest streak 1/2" in startup_log.text
    assert "startup attempt 2/3 ready" in startup_log.text


def test_startup_exhaustion_classifies_rejections_and_releases_all_attempts(fake_rs, tmp_path, monkeypatch, startup_log):
    pipelines = [FakePipeline(fake_rs.devices, fake_rs.intr) for _ in range(3)]
    bad_shape = pair(number=6)
    bad_shape.color.data = np.zeros((1, 1, 3), np.uint8)
    pipelines[0].queue.extend([
        pair(number=5), pair(number=6, depth_number=5), pair(number=4), pair(number=6, color_ms=2),
        Frames(None, pair().depth), Frames(pair().color, None),
        pair(number=6, depth_domain="hardware_clock"), pair(number=6, depth_ms=999),
        pair(number=6, depth_ms=float("nan")), bad_shape,
    ])
    factory = iter(pipelines)
    monkeypatch.setattr(sys.modules["pyrealsense2"], "pipeline", lambda _: next(factory))
    backend = camera(startup_warmup_frames=2, startup_attempts=3, startup_retry_delay_s=0)
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: backend)
    monkeypatch.setattr(live_perception, "build_pipeline", lambda *_: pytest.fail("GPU models loaded before readiness"))
    config = tmp_path / "perception.yaml"
    config.write_text("{}\n")
    assert live_perception.main(["--config", str(config), "--backend", "mock:camera",
                                "--output", str(tmp_path)]) == 1
    metrics = json.loads((tmp_path / "live_metrics.json").read_text())
    assert "startup failed after 3 attempts" in metrics["fatal_error"] and metrics["processed_frames"] == 0
    assert metrics["camera_startup"]["attempt_count"] == 3
    assert not metrics["camera_startup"]["hardware_reset_enabled"]
    assert metrics["camera_startup"]["hardware_reset_count"] == 0
    for reason in ("no_sdk_frame", "missing_rgb", "missing_depth", "duplicate_frame", "old_frame_number",
                   "old_timestamp", "timestamp_domain_mismatch", "timestamp_skew", "invalid_timestamp", "invalid_frame"):
        assert reason in startup_log.text
    assert "unexpected RealSense color image shape or dtype" in startup_log.text
    assert startup_log.text.count("timed out:") == 3
    assert [(pipeline.started_count, pipeline.stops) for pipeline in pipelines] == [(1, 1)] * 3


@pytest.mark.parametrize("phase", ["warmup", "retry_delay"])
def test_live_ctrl_c_cancels_camera_startup_and_releases_session(fake_rs, tmp_path, monkeypatch, phase):
    pipeline = fake_rs.pipeline
    pipeline.queue.clear()
    backend = camera(startup_frame_timeout_s=1 if phase == "warmup" else 0.05, startup_attempts=3)
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: backend)
    monkeypatch.setattr(live_perception, "build_pipeline", lambda *_: pytest.fail("GPU models loaded before readiness"))

    def interrupt(_session):
        event = pipeline.polled if phase == "warmup" else pipeline.stopped
        assert event.wait(2)
        raise KeyboardInterrupt

    monkeypatch.setattr(live_perception, "_LivePreview", lambda: SimpleNamespace(run=interrupt, close=lambda: None))
    config = tmp_path / "perception.yaml"
    config.write_text("{}\n")
    assert live_perception.main(["--config", str(config), "--backend", "mock:camera",
                                "--output", str(tmp_path), "--show"]) == 0
    assert pipeline.started_count == pipeline.stops == 1
    metrics = json.loads((tmp_path / "live_metrics.json").read_text())
    assert metrics["interrupted"] and metrics["fatal_error"] is None and metrics["processed_frames"] == 0


@pytest.fixture
def reset_rs(fake_rs, monkeypatch):
    other, old_device = fake_rs.devices
    new_device = FakeDevice(old_device.serial)
    new_device.first_depth_sensor = lambda: SimpleNamespace(get_depth_scale=lambda: 0.004)
    new_intr = SimpleNamespace(**(vars(fake_rs.intr) | {"fx": 5.0}))
    fake_rs.pipeline.queue.clear()
    state = SimpleNamespace(requests=0, polls=0, can_reconnect=True, reset_error=None, reset_matches=1,
                            submitted=threading.Event(), probing=threading.Event(), started=[], new_device=new_device,
                            pipelines=[fake_rs.pipeline, FakePipeline([], new_intr), FakePipeline([], new_intr)])

    def request_reset():
        assert not state.started or state.started[-1].stops == 1
        state.requests += 1
        if state.reset_error:
            raise RuntimeError(state.reset_error)
        state.submitted.set()

    def old_supports(info):
        assert not state.submitted.is_set(), "used a pre-reset device handle"
        return FakeDevice.supports(old_device, info)

    old_device.supports = old_supports
    old_device.hardware_reset = request_reset
    other.hardware_reset = lambda: pytest.fail("reset a different camera")
    new_device.hardware_reset = lambda: pytest.fail("exceeded the reset limit")

    def context():
        after_reset = state.submitted.is_set()

        def query_devices():
            assert after_reset == state.submitted.is_set(), "reused an old SDK context"
            if after_reset:
                state.polls += 1
                state.probing.set()
                return [other, new_device] if state.can_reconnect and state.polls > 1 else [other]
            if fake_rs.pipeline.stops:
                return [other, *[old_device] * state.reset_matches]
            return [other, old_device]

        return SimpleNamespace(query_devices=query_devices)

    def pipeline(context):
        candidate = state.pipelines[len(state.started)]
        candidate.devices = context.query_devices()
        state.started.append(candidate)
        return candidate

    sdk = sys.modules["pyrealsense2"]
    monkeypatch.setattr(sdk, "context", context)
    monkeypatch.setattr(sdk, "pipeline", pipeline)
    return state


def reset_camera(**options):
    return camera(**(dict(startup_hardware_reset=True, startup_attempts=3, startup_retry_delay_s=0,
                          hardware_reset_settle_s=0, hardware_reset_reconnect_timeout_s=0.75) | options))


def test_reset_is_skipped_when_camera_is_ready(reset_rs):
    reset_rs.pipelines[0].queue.append(pair())
    backend = reset_camera()
    try:
        backend.start()
        assert backend.startup_metrics["status"] == "ready"
    finally:
        backend.stop()
    assert backend.startup_metrics["hardware_reset_count"] == reset_rs.requests == 0
    assert sum(p.stops for p in reset_rs.pipelines) == 1


def test_reset_matches_serial_and_uses_fresh_sessions_and_calibration(reset_rs, startup_log):
    reset_rs.pipelines[1].queue.extend(pair(number=n) for n in (1, 2, 3))
    backend = reset_camera(startup_warmup_frames=2)
    with LiveFrameSource(backend, startup_timeout_s=0.01) as source:
        frame = next(iter(source))
        assert (frame.frame_number, frame.stream_epoch, frame.K[0, 0]) == (3, 1, 5)
        assert frame.depth_m[0, 0] == 2
        assert len(reset_rs.started) == 2 and reset_rs.started[-1].stops == 0
    metrics = backend.startup_metrics
    assert metrics["status"] == "ready" and metrics["attempt_count"] == 2
    assert metrics["hardware_reset_count"] == reset_rs.requests == 1
    record, = metrics["hardware_resets"]
    assert record["trigger"] == "no_sdk_frame" and record["submitted"] and record["reconnected"]
    assert record["validation_attempt"] == 2 and record["validation_status"] == "ready"
    assert record["reconnect_wait_s"] > 0 and record["failure_reason"] is None
    assert [pipeline.stops for pipeline in reset_rs.started] == [1, 1]
    assert startup_log.text.index("Hardware reset requested") < startup_log.text.index("Camera reconnected")
    assert startup_log.text.index("Camera reconnected") < startup_log.text.index("Camera ready")


@pytest.mark.parametrize("failure, message", [
    ("missing", "found 0"), ("ambiguous", "found 2"), ("request", "mock reset error"),
    ("reconnect", "configured camera did not reappear"),
])
def test_reset_failure_reports_state_without_reopening(reset_rs, startup_log, failure, message):
    if failure in ("missing", "ambiguous"):
        reset_rs.reset_matches = 0 if failure == "missing" else 2
    elif failure == "request":
        reset_rs.reset_error = "mock reset error"
    else:
        reset_rs.can_reconnect = False
    backend = reset_camera(hardware_reset_reconnect_timeout_s=0.05)
    with pytest.raises(RuntimeError, match=message):
        backend.start()
    metrics = backend.startup_metrics
    assert metrics["status"] == "failed" and message in metrics["failure_reason"]
    record, = metrics["hardware_resets"]
    assert message in record["failure_reason"]
    assert record["submitted"] == (failure == "reconnect") and not record["reconnected"]
    assert record["validation_attempt"] is None and record["validation_status"] is None
    assert metrics["hardware_reset_count"] == reset_rs.requests == int(failure in ("request", "reconnect"))
    assert "Camera ready" not in startup_log.text
    first, = reset_rs.started
    assert first.stops == 1


@pytest.mark.parametrize("attempts, expected_resets", [(1, 0), (3, 1)])
def test_reset_cannot_exceed_reset_or_startup_limits(reset_rs, attempts, expected_resets):
    backend = reset_camera(startup_attempts=attempts)
    with pytest.raises(TimeoutError, match=f"startup failed after {attempts} attempts"):
        backend.start()
    metrics = backend.startup_metrics
    assert metrics["attempt_count"] == len(reset_rs.started) == attempts
    assert metrics["hardware_reset_count"] == reset_rs.requests == expected_resets
    assert all(pipeline.stops == 1 for pipeline in reset_rs.started)
    if expected_resets:
        assert metrics["hardware_resets"][0]["validation_status"] == "timed_out"


def test_malformed_frames_follow_ordinary_retry_even_with_reset_enabled(reset_rs):
    reset_rs.pipelines[0].queue.append(Frames(None, pair().depth))
    reset_rs.pipelines[1].queue.append(pair())
    backend = reset_camera()
    try:
        backend.start()
        metrics = backend.startup_metrics
        assert metrics["status"] == "ready" and metrics["attempt_count"] == 2
        assert "missing_rgb" in metrics["attempts"][0]["reason"]
        assert metrics["hardware_reset_count"] == reset_rs.requests == 0
    finally:
        backend.stop()
    assert [pipeline.stops for pipeline in reset_rs.started] == [1, 1]


@pytest.mark.parametrize("phase", ["settling", "reconnect"])
def test_ctrl_c_cancels_reset_wait(reset_rs, tmp_path, monkeypatch, phase):
    reset_rs.can_reconnect = False
    backend = reset_camera(hardware_reset_settle_s=5 if phase == "settling" else 0,
                           hardware_reset_reconnect_timeout_s=5)
    monkeypatch.setattr(live_perception, "load_backend", lambda *_: backend)
    monkeypatch.setattr(live_perception, "build_pipeline", lambda *_: pytest.fail("loaded models while camera was offline"))

    def interrupt(_session):
        event = reset_rs.submitted if phase == "settling" else reset_rs.probing
        assert event.wait(2)
        raise KeyboardInterrupt

    monkeypatch.setattr(live_perception, "_LivePreview", lambda: SimpleNamespace(run=interrupt, close=lambda: None))
    config = tmp_path / "perception.yaml"
    config.write_text("{}\n")
    assert live_perception.main(["--config", str(config), "--backend", "mock:camera",
                                "--output", str(tmp_path), "--show"]) == 0
    metrics = json.loads((tmp_path / "live_metrics.json").read_text())
    startup = metrics["camera_startup"]
    assert metrics["interrupted"] and startup["status"] == "cancelled" and startup["attempt_count"] == 1
    assert startup["hardware_resets"][0]["submitted"] and not startup["hardware_resets"][0]["reconnected"]
    first, = reset_rs.started
    assert first.stops == 1


def test_reset_requires_explicit_serial():
    with pytest.raises(ValueError, match="requires an explicitly configured serial"):
        reset_camera(serial=None)


def test_camera_only_cli_reports_one_startup_and_releases_session(fake_rs, tmp_path, capsys):
    config = tmp_path / "camera.yaml"
    config.write_text(yaml.safe_dump({"live": {"camera": {"width": 8, "height": 6, "fps": 15,
                                                         "startup_warmup_frames": 1}}}))
    assert check_realsense_startup.main(["--config", str(config), "--serial", "two"]) == 0
    summary = json.loads(capsys.readouterr().out)
    assert summary["camera_startup"]["status"] == "ready" and summary["fatal_error"] is None
    assert not summary["camera_startup"]["hardware_reset_enabled"]
    assert fake_rs.pipeline.started.serial == "two" and fake_rs.pipeline.stops == 1
    assert fake_rs.pipeline.started.streams == [("color", 8, 6, "rgb8", 15), ("depth", 8, 6, "z16", 15)]


@pytest.fixture
def l515_rs(fake_rs, monkeypatch):
    template = Path(__file__).resolve().parents[1] / "configs" / "realsense_l515.yaml"
    options = yaml.safe_load(template.read_text())["live"]["camera"]
    options.update(serial="two", startup_warmup_frames=1, startup_attempts=1)
    vars(fake_rs.intr).update(width=1280, height=720, fx=850, fy=860, ppx=639, ppy=359, model="brown",
                             coeffs=[0.02, -0.01, 0.008, -0.004, 0.002])
    depth_intr = SimpleNamespace(width=640, height=480)
    depth_profile = SimpleNamespace(get_intrinsics=lambda: depth_intr)
    depth_profile.as_video_stream_profile = lambda: depth_profile
    fake_rs.pipeline.depth_profile = depth_profile
    device = fake_rs.devices[1]
    device.name = "Intel RealSense L515"
    fake_rs.distance_writes = []
    def write_distance(option, value):
        assert option == "min_distance"
        fake_rs.distance_writes.append(value)
        sensor.distance = value

    sensor = SimpleNamespace(get_depth_scale=lambda: 0.00025, distance=490.,
                             supports=lambda option: option == "min_distance",
                             get_option=lambda option: sensor.distance, set_option=write_distance)
    device.first_depth_sensor = lambda: sensor
    sys.modules["pyrealsense2"].option.min_distance = "min_distance"
    fake_rs.aligned.data = np.full((720, 1280), 4000, dtype=np.uint16)
    fake_rs.aligned.data[359, 638] = 0
    sdk = sys.modules["pyrealsense2"]

    def select(package, version):
        assert package == Path(options["sdk_package_dir"]) and version == "2.54.2.5684"
        assert fake_rs.pipeline.started_count == 0
        return sdk, {"version": version, "module_path": str(package / "__init__.py"), "python_abi": "mock"}

    monkeypatch.setattr(realsense, "load_realsense_sdk", select)
    colors = np.zeros((720, 1280, 3), dtype=np.uint8)
    depths = np.ones((480, 640), dtype=np.uint16)
    fake_rs.pipeline.queue.clear()
    for number, skew in enumerate((7, 21, 8, 20, 10), start=1):
        timestamp = 40 * number
        fake_rs.pipeline.queue.append(Frames(Frame(colors, number=number, ms=timestamp),
                                             Frame(depths, number=number + 10, ms=timestamp + skew)))
    return fake_rs, options


def test_l515_uses_independent_stream_profiles_and_dynamic_scale(l515_rs):
    fake, options = l515_rs
    backend = create_camera(options)
    try:
        backend.start()
        frame = backend.read(0.1)
        assert backend.last_pair_metadata() == (3, 13, 8, "global_time")
        assert fake.pipeline.started.streams == [("color", 1280, 720, "rgb8", 30), ("depth", 640, 480, "z16", 30)]
        assert fake.align_inputs[-1].depth.data.shape == (480, 640)
        assert frame.rgb.shape == (720, 1280, 3) and frame.depth_m.shape == (720, 1280)
        assert frame.depth_m[359, 639] == 1 and frame.depth_m[359, 638] == 0
        np.testing.assert_array_equal(frame.K, camera_matrix(fake.intr))
        assert frame.frame_id == "l515_color_optical_frame"
        assert backend.startup_metrics["min_distance"] == {"original_mm": 490., "actual_mm": 250.}
        assert fake.distance_writes == [250.]
    finally:
        backend.stop()
    assert fake.pipeline.stops == 1


@pytest.mark.parametrize("failure", ["unsupported", "ignored", "already_set"])
def test_l515_distance_option(l515_rs, failure):
    fake, options = l515_rs
    sensor = fake.devices[1].first_depth_sensor()
    backend = create_camera(options)
    if failure == "already_set":
        sensor.distance = 250.
        backend.start()
        backend.stop()
        assert fake.distance_writes == []
    else:
        if failure == "unsupported":
            sensor.supports = lambda option: False
        else:
            sensor.set_option = lambda option, value: None
        with pytest.raises(RuntimeError, match="min_distance"):
            backend.start()
    assert fake.pipeline.stops == 1


def test_l515_depth_cloud_deprojects_the_unaligned_frame_and_owns_vertices(l515_rs, monkeypatch):
    fake, options = l515_rs
    expected_depth = fake.pipeline.queue[2].depth
    vertices = np.full((480, 640, 3), 0.8, dtype=np.float32)
    rotation = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], dtype=float)
    fake.pipeline.extrinsics = SimpleNamespace(rotation=rotation.ravel(order="F"), translation=[0.1, 0.02, 0.03])

    def calculate(raw_depth):
        assert raw_depth is expected_depth and raw_depth is not fake.aligned

        def get_vertices(dims):
            assert dims == 3
            return vertices

        return SimpleNamespace(get_vertices=get_vertices)

    sdk = sys.modules["pyrealsense2"]
    monkeypatch.setattr(sdk, "pointcloud", lambda: SimpleNamespace(calculate=calculate), raising=False)
    backend = create_camera(options)
    try:
        backend.start()
        cloud, color_from_depth = backend.read_raw_depth_cloud(0.1)
    finally:
        backend.stop()
    vertices.fill(0)
    assert cloud.shape == (480, 640, 3) and np.all(cloud == np.float32(0.8))
    np.testing.assert_allclose(color_from_depth[:3, :3], rotation.T)
    np.testing.assert_allclose(color_from_depth[:3, 3], [-0.02, 0.1, -0.03])
    assert fake.pipeline.started_count == fake.pipeline.stops == 1


def test_l515_startup_cli_reports_capture_alignment_and_sync(l515_rs, tmp_path, capsys):
    fake, options = l515_rs
    config = tmp_path / "perception.yaml"
    config.write_text(yaml.safe_dump({"live": {"camera": options}}))
    assert check_realsense_startup.main(["--camera", "l515", "--config", str(config), "--frames", "3"]) == 0
    report = json.loads(capsys.readouterr().out)
    assert report["fatal_error"] is None
    startup = report["camera_startup"]
    assert startup["status"] == "ready" and startup["sdk"]["version"] == "2.54.2.5684"
    assert startup["global_time"] == {"requested": False, "options_applied": False}
    assert startup["profile"] == {
        "camera_model": "l515", "rgb_shape": [720, 1280, 3], "raw_depth_shape": [480, 640],
        "aligned_depth_shape": [720, 1280], "fps": 30, "color_distortion": "brown", "depth_scale_m": 0.00025,
    }
    capture = report["capture"]
    assert capture["requested"] == capture["received"] == capture["comparable_pairs"] == 3
    assert capture["timestamp_domains"] == {"global_time": 3}
    assert capture["sync_validation"] == "verified" and capture["unverified_pairs"] == 0
    assert capture["unique_rgb_frames"] == capture["unique_depth_frames"] == capture["pairs_within_threshold"] == 3
    assert capture["median_skew_ms"] == 10 and capture["max_skew_ms"] == capture["max_pair_skew_ms"] == 20
    assert capture["rgb_shape"] == [720, 1280, 3] and capture["aligned_depth_shape"] == [720, 1280]
    assert 0.9 < capture["mean_nonzero_depth_coverage"] < 1
    assert fake.pipeline.started_count == fake.pipeline.stops == 1


@pytest.mark.parametrize(("observed", "supported", "comparable"), [
    ("hardware_clock", (True, True), 0),
    ("hardware_clock", (True, False), 0),
    ("hardware_clock", (False, True), 0),
    ("global_time", (True, True), 3),
    ("transition", (True, True), 2),
])
def test_l515_global_time_diagnostic_checks_sensor_support_then_observed_domains(
    l515_rs, tmp_path, capsys, observed, supported, comparable,
):
    fake, options = l515_rs
    device = fake.devices[1]
    checks, writes = [], []

    def sensor(name, supports_option):
        def supports(option):
            assert option == "global_time_enabled"
            checks.append(name)
            return supports_option

        def set_option(option, value):
            assert checks == ["rgb", "depth"] and fake.pipeline.started_count == 0
            writes.append((name, option, value))

        return SimpleNamespace(supports=supports, set_option=set_option, get_depth_scale=lambda: 0.00025)

    active_depth = device.first_depth_sensor()
    device.first_color_sensor = lambda: sensor("rgb", supported[0])
    device.first_depth_sensor = lambda: active_depth if fake.pipeline.started_count else sensor("depth", supported[1])
    for index, frames in enumerate(fake.pipeline.queue):
        if observed == "hardware_clock" or index == 0 or (observed == "transition" and index == 1):
            frames.color.domain = frames.depth.domain = "hardware_clock"

    config = tmp_path / "perception.yaml"
    config.write_text(yaml.safe_dump({"live": {"camera": options}}))
    assert check_realsense_startup.main(["--camera", "l515", "--config", str(config), "--frames", "3",
                                        "--enable-global-time"]) == 0
    assert checks == ["rgb", "depth"]
    expected_writes = [(name, "global_time_enabled", 1.0) for name in checks] if all(supported) else []
    assert writes == expected_writes
    report = json.loads(capsys.readouterr().out)
    startup = report["camera_startup"]
    assert startup["global_time"] == {"requested": True, "options_applied": all(supported),
                                      "supported": dict(zip(checks, supported))}
    assert startup["warmup_timestamp_domain"] == "hardware_clock"
    capture = report["capture"]
    assert capture["comparable_pairs"] == capture["pairs_within_threshold"] == comparable
    assert capture["unverified_pairs"] == 3 - comparable
    assert capture["sync_validation"] == {0: "unverified", 2: "partial", 3: "verified"}[comparable]
    assert capture["max_skew_ms"] == (20 if comparable else None)
    assert capture["median_skew_ms"] == {0: None, 2: 14, 3: 10}[comparable]
    expected_domains = {name: count for name, count in (("hardware_clock", 3 - comparable),
                                                         ("global_time", comparable)) if count}
    assert capture["timestamp_domains"] == expected_domains
    assert fake.pipeline.started_count == fake.pipeline.stops == 1


def test_global_time_option_error_stops_before_streaming(l515_rs):
    fake, options = l515_rs
    device = fake.devices[1]

    def fail_set_option(_option, _value):
        raise RuntimeError("mock option failure")

    device.first_color_sensor = lambda: SimpleNamespace(supports=lambda _: True, set_option=lambda *_: None)
    device.first_depth_sensor = lambda: SimpleNamespace(supports=lambda _: True, set_option=fail_set_option)
    backend = create_camera(options | {"enable_global_time": True})
    try:
        with pytest.raises(RuntimeError, match="could not enable RealSense Global Time on the depth sensor"):
            backend.start()
    finally:
        backend.stop()
    assert not backend.startup_metrics["global_time"]["options_applied"]
    assert fake.pipeline.started_count == 0


def test_l515_reuses_startup_reset_and_revalidates_the_new_profile(reset_rs, l515_rs):
    fake, options = l515_rs
    recovered = reset_rs.pipelines[1]
    recovered.intrinsics = SimpleNamespace(**(vars(fake.intr) | {"fx": 855}))
    recovered.depth_profile = fake.pipeline.depth_profile
    recovered.queue.extend(fake.pipeline.queue)
    fake.pipeline.queue.clear()
    reset_rs.new_device.name = "Intel RealSense L515"
    reset_rs.new_device.first_depth_sensor = fake.devices[1].first_depth_sensor
    backend = create_camera(options | {"startup_hardware_reset": True, "startup_attempts": 2,
                                       "startup_frame_timeout_s": 0.02, "hardware_reset_settle_s": 0,
                                       "hardware_reset_reconnect_timeout_s": 0.75, "startup_retry_delay_s": 0})

    try:
        backend.start()
        frame = backend.read(0.1)
        assert frame.stream_epoch == 1 and frame.K[0, 0] == 855
        assert frame.depth_m.shape == (720, 1280)
        assert backend.startup_metrics["hardware_reset_count"] == reset_rs.requests == 1
        assert backend.startup_metrics["attempt_count"] == 2
        assert backend.startup_metrics["hardware_resets"][0]["validation_status"] == "ready"
    finally:
        backend.stop()
    assert [pipeline.stops for pipeline in reset_rs.started] == [1, 1]
    assert fake.distance_writes == [250., 490., 250., 490.]


def test_l515_brown_map_matches_off_axis_pinhole_rays(l515_rs):
    fake, _ = l515_rs
    intr = fake.intr
    map_x, map_y = realsense._rectification_maps(intr, sys.modules["pyrealsense2"].distortion, camera_matrix(intr))
    assert map_x.shape == map_y.shape == (720, 1280)
    for u, v in [(0, 0), (1279, 0), (639, 359), (220, 520), (1279, 719)]:
        x, y = (u - intr.ppx) / intr.fx, (v - intr.ppy) / intr.fy
        r2 = x * x + y * y
        k1, k2, p1, p2, k3 = intr.coeffs
        radial = 1 + k1 * r2 + k2 * r2**2 + k3 * r2**3
        raw_x = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x**2)
        raw_y = y * radial + 2 * p2 * x * y + p1 * (r2 + 2 * y**2)
        assert map_x[v, u] == pytest.approx(intr.ppx + intr.fx * raw_x, abs=1e-4)
        assert map_y[v, u] == pytest.approx(intr.ppy + intr.fy * raw_y, abs=1e-4)


def test_d456_remaps_rgbd_and_uses_calibrated_color_rays(fake_rs, d456_intrinsics):
    intr = d456_intrinsics
    vars(fake_rs.intr).update(vars(intr))
    rows, cols = np.indices((intr.height, intr.width))
    rgb = np.stack((cols % 251, rows % 251, (rows + cols) % 251), axis=-1).astype(np.uint8)
    raw_depth = (500 + cols % 13 + 2 * (rows % 11)).astype(np.uint16)
    u, v = D456_SDK_PIXELS[0, 0]
    raw_depth[round(v), round(u)] = 0
    fake_rs.aligned.data = raw_depth
    theta = 0.1
    cosine, sine = math.cos(theta), math.sin(theta)
    rotation = np.array([[cosine, 0, sine], [0, 1, 0], [-sine, 0, cosine]])
    fake_rs.pipeline.extrinsics = SimpleNamespace(rotation=rotation.ravel(order="F"), translation=[0, 0, 0.02])
    fake_rs.pipeline.queue.clear()
    fake_rs.pipeline.queue.extend(Frames(Frame(rgb, number=n, ms=40 + 33 * n),
                                         pair(number=n, color_ms=40 + 33 * n).depth) for n in (0, 1, 2))
    backend = camera(width=intr.width, height=intr.height, fps=30)
    with patch.object(realsense, "_rectification_maps", wraps=realsense._rectification_maps) as build_maps:
        backend.start()
        try:
            first, second = backend.read(0.1), backend.read(0.1)
        finally:
            backend.stop()
    build_maps.assert_called_once()
    assert fake_rs.pipeline.stops == 1
    col, row = 639, 479
    u, v = D456_SDK_PIXELS[col, row]
    maps = np.array([[u]], np.float32), np.array([[v]], np.float32)
    expected_rgb = cv2.remap(rgb, *maps, cv2.INTER_LINEAR)[0, 0]
    sensor_z = raw_depth[round(v), round(u)] * 0.002
    ray_x = (col - intr.ppx) / intr.fx
    for frame in (first, second):
        np.testing.assert_array_equal(frame.K, camera_matrix(intr))
        np.testing.assert_array_equal(frame.rgb[row, col], expected_rgb)
        assert frame.depth_m[0, 0] == 0
        assert frame.depth_m[row, col] == pytest.approx((sensor_z - 0.02) / (cosine - sine * ray_x))


@pytest.mark.parametrize("color_format, expected", [("rgb8", [1, 2, 3]), ("bgr8", [3, 2, 1])])
def test_selects_streams_and_converts_owned_aligned_rgbd(fake_rs, color_format, expected):
    backend = camera(color_format=color_format, frame_id="lab_color_optical_frame")
    frames = pair(number=15, color_ms=40)
    fake_rs.pipeline.queue.append(frames)
    fake_rs.aligned.data[0, :3] = [0, 25, 3000]
    backend.start()
    frame = backend.read(0.1)
    assert fake_rs.pipeline.started.serial == "two"
    assert fake_rs.pipeline.started.streams == [("color", 8, 6, color_format, 15), ("depth", 8, 6, "z16", 15)]
    assert fake_rs.align_inputs[1:] == [frames]
    assert frame.rgb[0, 0].tolist() == expected
    assert frame.rgb.flags.c_contiguous
    assert frame.depth_m.dtype == np.float32
    np.testing.assert_array_equal(frame.depth_m[0, :4], [0, 0, 0, 1])
    np.testing.assert_allclose(frame.K, [[4, 0, 3], [0, 4.2, 2], [0, 0, 1]])
    assert frame.frame_number == 15 and frame.timestamp_ns == 40_000_000
    assert frame.frame_id == "lab_color_optical_frame" and frame.acquisition_monotonic_ns > 0
    frames.color.data.fill(0)
    fake_rs.aligned.data.fill(0)
    backend.stop()
    backend.stop()
    assert fake_rs.pipeline.stops == 1
    assert frame.rgb[0, 0].tolist() == expected and frame.depth_m[0, 4] == 1


@pytest.mark.parametrize("model", ["brown", "modified"])
def test_rectification_applies_one_map_to_rgb_and_aligned_depth(fake_rs, model):
    intr = fake_rs.intr
    intr.model = model
    intr.coeffs = [0.2, 0.03, 0.08, -0.02, 0.001]
    raw_depth = np.arange(48, dtype=np.uint16).reshape(6, 8) * 12 + 500
    fake_rs.aligned.data[:] = raw_depth
    frames = pair()
    frames.color.data[:, :, 0] = raw_depth % 255
    fake_rs.pipeline.queue.append(frames)
    backend = camera()
    backend.start()
    frame = backend.read(0.1)
    backend.stop()

    # Evaluate the SDK forward projection independently for one off-axis ray.
    row, col = 4, 5
    x, y = (col - intr.ppx) / intr.fx, (row - intr.ppy) / intr.fy
    r2 = x * x + y * y
    k1, k2, p1, p2, k3 = intr.coeffs
    radial = 1 + k1 * r2 + k2 * r2**2 + k3 * r2**3
    tx, ty = (x * radial, y * radial) if model == "modified" else (x, y)
    u = intr.ppx + intr.fx * (x * radial + 2 * p1 * tx * ty + p2 * (r2 + 2 * tx**2))
    v = intr.ppy + intr.fy * (y * radial + 2 * p2 * tx * ty + p1 * (r2 + 2 * ty**2))
    maps = np.array([[u]], np.float32), np.array([[v]], np.float32)
    expected_color = cv2.remap(frames.color.data, *maps, cv2.INTER_LINEAR)[0, 0]
    assert np.array_equal(frame.rgb[row, col], expected_color)
    assert frame.depth_m[row, col] == pytest.approx(raw_depth[round(v), round(u)] * 0.002)
    assert not np.array_equal(frame.rgb, frames.color.data)
    assert set(np.round(frame.depth_m.ravel() / 0.002)).issubset({0, *raw_depth.ravel()})


def test_skips_bad_pairs_and_duplicate_frames_and_preserves_clock_semantics(fake_rs):
    skewed = pair(depth_ms=100)
    device_clock = pair(number=5, domain="hardware_clock", depth_ms=700)
    mixed_clock = pair(number=6, domain="system_time", depth_domain="hardware_clock", depth_ms=700)
    host_clock = pair(number=7, domain="system_time", color_ms=40)
    fake_rs.pipeline.queue.extend([Frames(None, None), skewed, device_clock, device_clock, mixed_clock, host_clock])
    backend = camera()
    backend.start()
    first = backend.read(0.1)
    assert first.timestamp_ns is None and first.frame_number == 5
    assert backend.last_pair_metadata() == (5, 5, None, "hardware_clock")
    second = backend.read(0.1)
    assert second.timestamp_ns == 40_000_000 and second.frame_number == 7
    assert fake_rs.align_inputs[1:] == [device_clock, host_clock]
    assert backend.read(0.01) is None
    backend.stop()


def test_converts_depth_sensor_z_to_the_color_optical_axis(fake_rs):
    theta = 0.1
    cosine, sine = np.cos(theta), np.sin(theta)
    rotation = np.array([[cosine, 0, sine], [0, 1, 0], [-sine, 0, cosine]])
    fake_rs.pipeline.extrinsics = SimpleNamespace(rotation=rotation.ravel(order="F"), translation=[0, 0, 0.02])
    fake_rs.aligned.data[0, 0] = 0
    fake_rs.pipeline.queue.append(pair())
    backend = camera()
    backend.start()
    frame = backend.read(0.1)
    backend.stop()
    assert frame.depth_m[0, 0] == 0
    x = (5 - fake_rs.intr.ppx) / fake_rs.intr.fx
    assert frame.depth_m[2, 5] == pytest.approx((1 - 0.02) / (cosine - sine * x))


def test_multiple_devices_require_serial_and_absent_serial_fails(fake_rs):
    with pytest.raises(RuntimeError, match="configure a serial"):
        camera(serial=None).start()
    with pytest.raises(RuntimeError, match="unavailable"):
        camera(serial="missing").start()
    fake_rs.devices.clear()
    with pytest.raises(RuntimeError, match="no accessible"):
        camera().start()
    assert fake_rs.pipeline.started is None


@pytest.mark.parametrize("failure", ["startup", "distortion", "invalid_inverse", "grid"])
def test_cleans_up_startup_and_frame_errors(fake_rs, failure):
    backend = camera()
    if failure == "startup":
        fake_rs.pipeline.start_error = RuntimeError("could not resolve profile")
        with pytest.raises(RuntimeError, match="could not resolve profile"):
            backend.start()
    elif failure == "distortion":
        fake_rs.intr.model = "unknown_model"
        with pytest.raises(RuntimeError, match="unsupported.*unknown_model"):
            backend.start()
    elif failure == "invalid_inverse":
        fake_rs.intr.model = "inverse"
        fake_rs.intr.coeffs[0] = float("nan")
        with pytest.raises(RuntimeError, match="invalid RealSense color distortion coefficients"):
            backend.start()
    else:
        fake_rs.aligned.data = np.ones((3, 4), np.uint16)
        fake_rs.pipeline.queue.append(pair())
        source = LiveFrameSource(backend)
        with pytest.raises(RuntimeError, match="depth must match the color pixel grid"):
            next(iter(source))
    backend.stop()
    assert fake_rs.pipeline.stops == 1


@pytest.mark.parametrize("set_error", [False, True])
def test_disconnect_or_sdk_error_is_reported_and_pipeline_stops(fake_rs, set_error):
    if set_error:
        fake_rs.pipeline.poll_error = RuntimeError("USB transfer failed")
    else:
        fake_rs.devices[1].connected = False
    source = LiveFrameSource(camera(), read_timeout_s=0.01)
    with pytest.raises(RuntimeError, match="USB transfer failed" if set_error else "disconnected"):
        next(iter(source))
    source.close()
    assert fake_rs.pipeline.stops == 1


def test_stop_wakes_long_read(fake_rs):
    backend = camera()
    backend.start()
    fake_rs.pipeline.polled.clear()
    values = []
    thread = threading.Thread(target=lambda: values.append(backend.read(5)), daemon=True)
    thread.start()
    assert fake_rs.pipeline.polled.wait(1)
    backend.stop()
    thread.join(1)
    assert not thread.is_alive() and values == [None]
    assert fake_rs.pipeline.stops == 1


def test_stop_during_start_releases_pipeline_once(fake_rs, monkeypatch):
    entered, finish = threading.Event(), threading.Event()
    start = fake_rs.pipeline.start

    def blocked_start(config):
        entered.set()
        assert finish.wait(1)
        return start(config)

    monkeypatch.setattr(fake_rs.pipeline, "start", blocked_start)
    backend = camera()
    thread = threading.Thread(target=backend.start, daemon=True)
    thread.start()
    assert entered.wait(1)
    backend.stop()
    finish.set()
    thread.join(1)
    assert not thread.is_alive()
    assert backend.read(0) is None and fake_rs.pipeline.stops == 1


def test_dependency_is_lazy(monkeypatch):
    monkeypatch.setitem(sys.modules, "pyrealsense2", None)
    backend = camera()
    with pytest.raises(RuntimeError, match="optional pyrealsense2"):
        backend.start()


def test_policy_reset_before_first_pipeline(reset_rs):
    reset_rs.pipelines[0].queue.append(pair())
    backend = reset_camera(reset_before_stream=True)
    try:
        backend.start()
        assert reset_rs.requests == len(reset_rs.started) == 1
        record, = backend.startup_metrics["hardware_resets"]
        assert record["trigger"] == "before_stream"
        assert record["validation_attempt"] == 1 and record["validation_status"] == "ready"
    finally:
        backend.stop()
