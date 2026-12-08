"""Optional USB RealSense backend for the aligned, pinhole RGB-D contract."""

from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Mapping
from contextlib import suppress
from dataclasses import dataclass
from typing import Any

import numpy as np

from .interfaces import RGBDFrame
from .rgbd import bgr_to_rgb, depth_to_metres

log = logging.getLogger(__name__)


@dataclass(frozen=True)
class _Stream:
    pipeline: Any
    device: Any
    align: Any
    serial: str
    K: np.ndarray
    maps: tuple[np.ndarray, np.ndarray] | None
    depth_scale: float
    depth_axis_on_color_rays: np.ndarray
    depth_axis_offset_m: float
    host_clock_domains: tuple[Any, Any]


def _rectification_maps(intrinsics, distortion, K):
    model = intrinsics.model
    size = intrinsics.width, intrinsics.height
    coefficients = np.asarray(intrinsics.coeffs, dtype=np.float64)
    if coefficients.shape != (5,) or not np.isfinite(coefficients).all():
        raise ValueError("invalid RealSense color distortion coefficients")
    if model == distortion.none:
        return None
    if model not in (
        distortion.brown_conrady,
        distortion.modified_brown_conrady,
        distortion.inverse_brown_conrady,
    ):
        raise ValueError(f"unsupported RealSense color distortion model: {model}")
    if not np.any(coefficients):
        return None
    if model == distortion.brown_conrady:
        import cv2

        return cv2.initUndistortRectifyMap(K, coefficients, None, K, size, cv2.CV_32FC1)

    # remap samples the raw grid for each output pinhole ray, so use forward
    # projection. librealsense v2.56.5 rs2_project_point_to_pixel uses this same
    # branch for modified and inverse Brown-Conrady. Its tangential terms use
    # the radially scaled x/y but keep r² from the original ray.
    y, x = np.indices(size[::-1], dtype=np.float64)
    x = (x - intrinsics.ppx) / intrinsics.fx
    y = (y - intrinsics.ppy) / intrinsics.fy
    r2 = x * x + y * y
    k1, k2, p1, p2, k3 = coefficients
    radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
    x, y = x * radial, y * radial
    dx = x + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    dy = y + 2 * p2 * x * y + p1 * (r2 + 2 * y * y)
    return (
        (intrinsics.fx * dx + intrinsics.ppx).astype(np.float32),
        (intrinsics.fy * dy + intrinsics.ppy).astype(np.float32),
    )


class RealSenseCameraBackend:
    """One USB acquisition session. Reopen with a fresh backend after disconnect."""

    def __init__(
        self,
        *,
        serial: str | None = None,
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        color_format: str = "rgb8",
        min_depth_m: float = 0.1,
        max_depth_m: float = 3.0,
        max_pair_skew_ms: float = 20.0,
        frame_id: str = "camera_color_optical_frame",
    ) -> None:
        if serial is not None and (not isinstance(serial, str) or not serial.strip()):
            raise ValueError("RealSense serial must be a quoted nonempty string or null")
        if any(type(value) is not int or value <= 0 for value in (width, height, fps)):
            raise ValueError("RealSense width, height and fps must be positive integers")
        if color_format not in ("rgb8", "bgr8"):
            raise ValueError("RealSense color_format must be rgb8 or bgr8")
        if not (math.isfinite(max_depth_m) and 0 <= min_depth_m < max_depth_m):
            raise ValueError("invalid RealSense depth range")
        if not (math.isfinite(max_pair_skew_ms) and max_pair_skew_ms > 0):
            raise ValueError("max_pair_skew_ms must be finite and positive")
        if not isinstance(frame_id, str) or not frame_id.strip():
            raise ValueError("RealSense frame_id must be nonempty")
        self.serial = serial
        self.width, self.height, self.fps = width, height, fps
        self.color_format = color_format
        self.min_depth_m, self.max_depth_m = min_depth_m, max_depth_m
        self.max_pair_skew_ms = max_pair_skew_ms
        self.frame_id = frame_id
        self._stop_requested = threading.Event()
        self._lock = threading.Lock()
        self._stream: _Stream | None = None
        self._last_frame_number: int | None = None
        self._last_domains: tuple[Any, Any] | None = None

    def start(self) -> None:
        if self._stop_requested.is_set():
            raise RuntimeError("use a new RealSense backend after stopping")
        if self._stream is not None:
            return
        try:
            import pyrealsense2 as rs
        except ImportError as exc:
            raise RuntimeError("install the optional pyrealsense2 dependency for USB input") from exc

        context = rs.context()
        serials = [device.get_info(rs.camera_info.serial_number)
                   for device in context.query_devices()
                   if device.supports(rs.camera_info.serial_number)]
        if not serials:
            raise RuntimeError("no accessible RealSense camera found")
        if self.serial is None and len(serials) != 1:
            raise RuntimeError("multiple RealSense cameras found; configure a serial number")
        serial = self.serial or serials[0]
        if serial not in serials:
            raise RuntimeError(f"RealSense camera {serial} is unavailable")

        pipeline = rs.pipeline(context)
        config = rs.config()
        config.enable_device(serial)
        config.enable_stream(rs.stream.color, self.width, self.height,
                             getattr(rs.format, self.color_format), self.fps)
        config.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
        published = False
        try:
            profile = pipeline.start(config)
            device = profile.get_device()
            color = profile.get_stream(rs.stream.color).as_video_stream_profile()
            depth = profile.get_stream(rs.stream.depth)
            intr = color.get_intrinsics()
            K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]],
                         dtype=np.float32)
            if (intr.width, intr.height) != (self.width, self.height):
                raise ValueError("active RealSense color dimensions differ from requested profile")
            if not np.isfinite(K).all() or min(intr.fx, intr.fy) <= 0:
                raise ValueError("invalid RealSense color intrinsics")
            scale = device.first_depth_sensor().get_depth_scale()
            if not math.isfinite(scale) or scale <= 0:
                raise ValueError("invalid RealSense depth scale")
            maps = _rectification_maps(intr, rs.distortion, K)
            # SDK alignment reprojects pixels but transfers the original Z16 sample.
            # Express each unit pinhole color ray's axial component in the depth camera.
            extrinsics = color.get_extrinsics_to(depth)
            depth_axis = np.asarray(extrinsics.rotation, dtype=np.float32).reshape(3, 3, order="F")[2]
            offset = float(extrinsics.translation[2])
            x = (np.arange(self.width, dtype=np.float32) - intr.ppx) / intr.fx
            y = (np.arange(self.height, dtype=np.float32) - intr.ppy) / intr.fy
            depth_axis_on_rays = depth_axis[0] * x + depth_axis[1] * y[:, None] + depth_axis[2]
            if not math.isfinite(offset) or not np.all(np.isfinite(depth_axis_on_rays) & (depth_axis_on_rays > 0)):
                raise ValueError("invalid RealSense color-to-depth extrinsics")
            stream = _Stream(
                pipeline, device, rs.align(rs.stream.color), serial, K, maps, scale,
                depth_axis_on_rays, offset, (rs.timestamp_domain.global_time, rs.timestamp_domain.system_time),
            )
            with self._lock:
                if not self._stop_requested.is_set():
                    self._stream = stream
                    published = True
            if published:
                log.info("RealSense %s at %sx%s @ %s Hz (%s), K=%s, distortion=%s %s, depth_scale=%s m/unit",
                         serial, intr.width, intr.height, color.fps(), self.color_format, K.tolist(),
                         intr.model, list(intr.coeffs), scale)
        except Exception as exc:
            raise RuntimeError(f"RealSense {serial} failed to start: {exc}") from exc
        finally:
            if not published:
                # stop() can race initialization. Only the thread that owns the
                # local pipeline closes it until initialization publishes it.
                with suppress(RuntimeError):
                    pipeline.stop()

    def read(self, timeout_s: float) -> RGBDFrame | None:
        if not math.isfinite(timeout_s) or timeout_s < 0:
            raise ValueError("RealSense read timeout must be finite and nonnegative")
        deadline = time.monotonic() + timeout_s
        while not self._stop_requested.is_set():
            with self._lock:
                stream = self._stream
                if stream is None:
                    if self._stop_requested.is_set():
                        return None
                    raise RuntimeError("start the RealSense backend before reading")
                try:
                    frames = stream.pipeline.poll_for_frames()
                except RuntimeError as exc:
                    raise RuntimeError(f"RealSense {stream.serial} frame poll failed: {exc}") from exc
            if frames:
                frame = self._convert(stream, frames, time.monotonic_ns())
                if frame is not None:
                    return None if self._stop_requested.is_set() else frame
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                if not self._stop_requested.is_set() and not stream.device.is_connected():
                    raise RuntimeError(f"RealSense {stream.serial} disconnected")
                return None
            self._stop_requested.wait(min(remaining, 0.005))
        return None

    def _convert(self, stream, frames, acquisition_ns):
        color, raw_depth = frames.get_color_frame(), frames.get_depth_frame()
        if not color or not raw_depth:
            return None
        number = color.get_frame_number()
        if number == self._last_frame_number:
            return None
        if self._last_frame_number is not None and number < self._last_frame_number:
            raise RuntimeError(f"RealSense {stream.serial} frame numbering restarted")
        domains = color.get_frame_timestamp_domain(), raw_depth.get_frame_timestamp_domain()
        if domains != self._last_domains:
            log.info("RealSense %s timestamp domains: color=%s depth=%s", stream.serial, *domains)
            self._last_domains = domains
        color_ms, depth_ms = color.get_timestamp(), raw_depth.get_timestamp()
        timestamp_ns = None
        if domains[0] in stream.host_clock_domains and math.isfinite(color_ms) and color_ms > 0:
            if domains[0] == domains[1] and (
                not math.isfinite(depth_ms) or depth_ms <= 0
                or abs(color_ms - depth_ms) > self.max_pair_skew_ms
            ):
                return None
            timestamp_ns = round(color_ms * 1_000_000)

        depth_frame = stream.align.process(frames).get_depth_frame()
        if not depth_frame:
            return None
        image = np.asanyarray(color.get_data())
        depth = np.asanyarray(depth_frame.get_data())
        if image.shape != (self.height, self.width, 3) or image.dtype != np.uint8:
            raise ValueError("unexpected RealSense color image shape or dtype")
        if depth.shape != image.shape[:2] or depth.dtype != np.uint16:
            raise ValueError("RealSense aligned Z16 depth must match the color pixel grid")
        if stream.maps is not None:
            import cv2

            image = cv2.remap(image, *stream.maps, cv2.INTER_LINEAR)
            depth = cv2.remap(depth, *stream.maps, cv2.INTER_NEAREST)
        # Even with no remap, returned arrays must outlive the SDK's frame buffers.
        rgb = bgr_to_rgb(image) if self.color_format == "bgr8" else image.copy(order="C")
        depth_m = depth_to_metres(depth, stream.depth_scale, min_depth_m=0.0)
        depth_m -= stream.depth_axis_offset_m
        depth_m /= stream.depth_axis_on_color_rays
        invalid = (depth == 0) | (depth_m < self.min_depth_m) | (depth_m > self.max_depth_m)
        depth_m[invalid] = 0.0
        frame = RGBDFrame(
            rgb=rgb,
            depth_m=depth_m,
            K=stream.K.copy(),
            frame_number=number,
            timestamp_ns=timestamp_ns,
            frame_id=self.frame_id,
            acquisition_monotonic_ns=acquisition_ns,
        )
        self._last_frame_number = number
        return frame

    def stop(self) -> None:
        self._stop_requested.set()
        with self._lock:
            stream, self._stream = self._stream, None
        if stream is not None:
            stream.pipeline.stop()


def create_camera(options: Mapping[str, Any]) -> RealSenseCameraBackend:
    return RealSenseCameraBackend(**options)
