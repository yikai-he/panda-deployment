"""Offline and live RGB-D sources producing the same :class:`RGBDFrame` contract."""

from __future__ import annotations

import json
import math
import threading
import time
from collections.abc import Iterator
from dataclasses import replace
from pathlib import Path
from typing import Protocol

import numpy as np

from .interfaces import RGBDFrame
from .rgbd import bgr_to_rgb, depth_to_metres


class CameraBackend(Protocol):
    """Optional hardware adapter used by :class:`LiveFrameSource`.

    ``read`` should block for at most ``timeout_s`` and return the most recent
    aligned frame, or ``None`` for a temporary interruption. ``stop`` must be
    idempotent and should unblock an in-progress ``read``.
    """

    def start(self) -> None: ...

    def read(self, timeout_s: float) -> RGBDFrame | None: ...

    def stop(self) -> None: ...


class LiveFrameSource:
    """Acquire camera frames continuously while retaining only the latest frame.

    Acquisition runs in one background thread so slow inference cannot create an
    unbounded queue. Frames overwritten before consumption are counted in
    ``dropped_frames``. Hardware-specific SDKs belong in camera backends.
    """

    def __init__(
        self,
        backend: CameraBackend,
        *,
        read_timeout_s: float = 0.25,
        retry_delay_s: float = 0.01,
        startup_timeout_s: float = 5.0,
        shutdown_timeout_s: float = 2.0,
        no_frame_timeout_s: float = 10.0,
    ) -> None:
        for name, value in (
            ("read_timeout_s", read_timeout_s),
            ("retry_delay_s", retry_delay_s),
            ("startup_timeout_s", startup_timeout_s),
            ("shutdown_timeout_s", shutdown_timeout_s),
            ("no_frame_timeout_s", no_frame_timeout_s),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        self.backend = backend
        self.read_timeout_s = read_timeout_s
        self.retry_delay_s = retry_delay_s
        self.startup_timeout_s = startup_timeout_s
        self.shutdown_timeout_s = shutdown_timeout_s
        self.no_frame_timeout_s = no_frame_timeout_s
        self.dropped_frames = 0
        self._condition = threading.Condition()
        self._stop_event = threading.Event()
        self._started = False
        self._backend_stop_lock = threading.Lock()
        self._backend_stopped = False
        self._thread: threading.Thread | None = None
        self._latest: RGBDFrame | None = None
        self._latest_pending = False
        self._ended = False
        self._error: BaseException | None = None
        self._startup_error: BaseException | None = None

    def acquisition_stamp(self):
        """Inspect camera liveness without consuming the pending RGB-D frame."""
        with self._condition:
            if self._ended or self._error or self._latest is None:
                return None
            return self._latest.acquisition_monotonic_ns

    def start(self) -> bool:
        """Wait for backend readiness. Return false when the run was stopped."""
        with self._condition:
            if self._stop_event.is_set():
                return False
            if self._thread is None:
                self._thread = threading.Thread(
                    target=self._acquire, name="rgbd-camera-acquisition", daemon=True
                )
                self._thread.start()
            # An optional backend warm-up and retry budget is separate from SDK initialization time.
            timeout = self.startup_timeout_s + getattr(self.backend, "startup_retry_budget_s", 0.0)
            ready = self._condition.wait_for(lambda: self._started or self._stop_event.is_set(), timeout)
            if self._stop_event.is_set():
                return False
        if not ready:
            self.close()
            raise TimeoutError("camera backend initialization timed out")
        if self._startup_error is not None:
            error = self._startup_error
            self.close()
            raise RuntimeError(f"camera backend initialization failed: {error}") from error
        return True

    def _stop_backend_once(self) -> None:
        with self._backend_stop_lock:
            if not self._backend_stopped:
                self._backend_stopped = True
                self.backend.stop()

    def _acquire(self) -> None:
        try:
            try:
                if not self._stop_event.is_set():
                    self.backend.start()
            except BaseException as exc:
                self._startup_error = exc
                self._error = exc
                return
            finally:
                with self._condition:
                    self._started = True
                    self._condition.notify_all()
            while not self._stop_event.is_set():
                try:
                    frame = self.backend.read(self.read_timeout_s)
                except StopIteration:
                    break
                if frame is None:
                    self._stop_event.wait(self.retry_delay_s)
                    continue
                if not isinstance(frame, RGBDFrame):
                    raise TypeError("camera backend read() must return RGBDFrame or None")
                if frame.acquisition_monotonic_ns is None:
                    frame = replace(frame, acquisition_monotonic_ns=time.monotonic_ns())
                with self._condition:
                    if self._latest_pending:
                        self.dropped_frames += 1
                    self._latest = frame
                    self._latest_pending = True
                    self._condition.notify_all()
        except BaseException as exc:
            self._error = exc
        finally:
            try:
                self._stop_backend_once()
            except BaseException as exc:
                if self._error is None:
                    self._error = exc
            with self._condition:
                self._ended = True
                self._condition.notify_all()

    def __iter__(self) -> Iterator[RGBDFrame]:
        if not self.start():
            return
        while True:
            with self._condition:
                ready = self._condition.wait_for(
                    lambda: self._latest_pending or self._ended or self._stop_event.is_set(),
                    timeout=self.no_frame_timeout_s,
                )
                if self._stop_event.is_set():
                    return
                if not ready:
                    raise TimeoutError(
                        f"no RGB-D frame received within {self.no_frame_timeout_s:g} s"
                    )
                if self._latest_pending:
                    assert self._latest is not None
                    frame = self._latest
                    self._latest_pending = False
                elif self._error is not None:
                    raise RuntimeError(f"camera acquisition failed: {self._error}") from self._error
                else:
                    return
            yield frame

    def request_stop(self) -> None:
        """Wake a waiting consumer and let its normal cleanup close the backend."""
        self._stop_event.set()
        with self._condition:
            self._condition.notify_all()

    def close(self) -> None:
        self.request_stop()
        if self._thread is not None and self._thread.is_alive():
            self._stop_backend_once()
            self._thread.join(self.shutdown_timeout_s)
            if self._thread.is_alive():
                raise TimeoutError("camera acquisition thread did not stop")

    def __enter__(self) -> LiveFrameSource:
        self.start()
        return self

    def __exit__(self, _type, _value, _traceback) -> None:
        self.close()


def _cv2():
    try:
        import cv2
    except ImportError as exc:  # pragma: no cover - environment-specific
        raise RuntimeError("OpenCV is required to read image/video sources") from exc
    return cv2


def _load_camera(path: Path) -> tuple[np.ndarray, float, str, dict[str, int]]:
    with path.open(encoding="utf-8") as stream:
        data = json.load(stream)
    if "K" not in data:
        raise ValueError(f"{path} has no K")
    K = np.asarray(data["K"], dtype=np.float32).reshape(3, 3)
    scale = float(data.get("depth_scale", 0.001))
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("camera depth_scale must be finite and positive")
    frame_id = str(data.get("frame_id", "camera_color_optical_frame"))
    raw_timestamps = data.get("timestamps_ns", {})
    if isinstance(raw_timestamps, list):
        timestamps = {str(i): int(value) for i, value in enumerate(raw_timestamps)}
    elif isinstance(raw_timestamps, dict):
        timestamps = {str(key): int(value) for key, value in raw_timestamps.items()}
    else:
        raise ValueError("timestamps_ns must be a list or object when supplied")
    return K, scale, frame_id, timestamps


def _numeric_pngs(directory: Path) -> dict[str, Path]:
    if not directory.is_dir():
        raise FileNotFoundError(directory)
    result = {
        path.stem: path for path in directory.glob("*.png") if path.stem.isdigit()
    }
    if not result:
        raise ValueError(f"no numeric PNG frames in {directory}")
    return result


class RecordedSequenceSource:
    """Read ``rgb/<id>.png``, ``depth/<id>.png`` and ``camera.json``.

    RGB/depth ID sets must match exactly: missing frames are errors, not omissions.
    """

    def __init__(
        self, root: str | Path, *, min_depth_m: float = 0.001, max_depth_m: float = 3.0
    ) -> None:
        self.root = Path(root)
        self.min_depth_m = min_depth_m
        self.max_depth_m = max_depth_m
        self.K, self.scale, self.frame_id, self.timestamps = _load_camera(
            self.root / "camera.json"
        )
        self.rgb_paths = _numeric_pngs(self.root / "rgb")
        self.depth_paths = _numeric_pngs(self.root / "depth")
        if self.rgb_paths.keys() != self.depth_paths.keys():
            missing_depth = sorted(self.rgb_paths.keys() - self.depth_paths.keys())
            missing_rgb = sorted(self.depth_paths.keys() - self.rgb_paths.keys())
            raise ValueError(
                f"unpaired frames: missing_depth={missing_depth}, missing_rgb={missing_rgb}"
            )
        self.ids = sorted(self.rgb_paths, key=int)

    def __iter__(self) -> Iterator[RGBDFrame]:
        cv2 = _cv2()
        for sequence_number, identifier in enumerate(self.ids):
            bgr = cv2.imread(str(self.rgb_paths[identifier]), cv2.IMREAD_COLOR)
            raw_depth = cv2.imread(
                str(self.depth_paths[identifier]), cv2.IMREAD_UNCHANGED
            )
            if bgr is None or raw_depth is None:
                raise ValueError(f"could not decode frame {identifier}")
            yield RGBDFrame(
                rgb=bgr_to_rgb(bgr),
                depth_m=depth_to_metres(
                    raw_depth,
                    self.scale,
                    min_depth_m=self.min_depth_m,
                    max_depth_m=self.max_depth_m,
                ),
                K=self.K.copy(),
                frame_number=int(identifier),
                timestamp_ns=self.timestamps.get(identifier),
                frame_id=self.frame_id,
            )
