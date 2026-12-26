"""Optional USB RealSense backend for the aligned, pinhole RGB-D contract."""

from __future__ import annotations

import logging
import math
import threading
import time
from collections import Counter
from collections.abc import Mapping
from contextlib import ExitStack, suppress
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from .interfaces import RGBDFrame
from .realsense_sdk import load_realsense_sdk
from .rgbd import bgr_to_rgb, depth_to_metres

log = logging.getLogger(__name__)


L515_MIN_DISTANCE_MM = 250.0


def _restore_distance(sensor, option, original):
    try:
        sensor.set_option(option, original)
        if not math.isclose(sensor.get_option(option), original, abs_tol=0.1):
            log.warning("L515 min_distance restore readback differs from %.1f mm", original)
    except RuntimeError as exc:
        log.warning("Could not restore L515 min_distance to %.1f mm: %s", original, exc)


def _configure_l515_distance(rs, sensor, cleanup):
    # The L515 option is in millimetres, independent of the Z16 depth scale.
    option = getattr(rs.option, "min_distance", None)
    if option is None or not sensor.supports(option):
        raise RuntimeError("L515 depth sensor does not support min_distance")
    original = float(sensor.get_option(option))
    if not math.isfinite(original):
        raise RuntimeError("Invalid L515 min_distance readback")
    if not math.isclose(original, L515_MIN_DISTANCE_MM, abs_tol=0.1):
        cleanup.callback(_restore_distance, sensor, option, original)
        sensor.set_option(option, L515_MIN_DISTANCE_MM)
    actual = float(sensor.get_option(option))
    if not math.isclose(actual, L515_MIN_DISTANCE_MM, abs_tol=0.1):
        raise RuntimeError(f"L515 min_distance expected {L515_MIN_DISTANCE_MM} mm, got {actual} mm")
    log.info("L515 min_distance %.1f mm (original %.1f mm)", actual, original)
    return {"original_mm": original, "actual_mm": actual}


class _WarmupTimeout(TimeoutError):
    def __init__(self, message: str, *, no_sdk_frames: bool) -> None:
        super().__init__(message)
        self.no_sdk_frames = no_sdk_frames


@dataclass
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
    comparable_pair_domains: tuple[Any, Any]
    epoch: int
    sdk: Any
    depth_from_color: Any
    cleanup: ExitStack
    last_numbers: tuple[int, int] | None = None
    last_domains: tuple[Any, Any] | None = None
    last_times: tuple[Any, float, float] | None = None
    last_pair_skew_ms: float | None = None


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
    """Confirm a USB session at startup and keep it open for live capture."""

    def __init__(
        self,
        *,
        serial: str | None = None,
        width: int = 640,
        height: int = 480,
        color_width: int | None = None,
        color_height: int | None = None,
        depth_width: int | None = None,
        depth_height: int | None = None,
        fps: int = 30,
        color_format: str = "rgb8",
        min_depth_m: float = 0.1,
        max_depth_m: float = 3.0,
        max_pair_skew_ms: float = 20.0,
        enable_global_time: bool = False,
        frame_id: str = "camera_color_optical_frame",
        startup_warmup_frames: int = 10,
        startup_frame_timeout_s: float = 5.0,
        startup_attempts: int = 3,
        startup_retry_delay_s: float = 2.5,
        startup_hardware_reset: bool = False,
        reset_before_stream: bool = False,
        hardware_reset_max_attempts: int = 1,
        hardware_reset_settle_s: float = 5.0,
        hardware_reset_reconnect_timeout_s: float = 20.0,
        camera_model: str | None = None,
        sdk_package_dir: str | None = None,
        sdk_version: str | None = None,
    ) -> None:
        if serial is not None and (not isinstance(serial, str) or not serial.strip()):
            raise ValueError("RealSense serial must be a quoted nonempty string or null")
        if any(type(value) is not int or value <= 0 for value in (width, height, fps)):
            raise ValueError("RealSense width, height and fps must be positive integers")
        for value in (color_width, color_height, depth_width, depth_height):
            if value is not None and (type(value) is not int or value <= 0):
                raise ValueError("RealSense color/depth dimensions must be positive integers")
        if color_format not in ("rgb8", "bgr8"):
            raise ValueError("RealSense color_format must be rgb8 or bgr8")
        if not (math.isfinite(max_depth_m) and 0 <= min_depth_m < max_depth_m):
            raise ValueError("invalid RealSense depth range")
        if not (math.isfinite(max_pair_skew_ms) and max_pair_skew_ms > 0):
            raise ValueError("max_pair_skew_ms must be finite and positive")
        if type(enable_global_time) is not bool:
            raise ValueError("RealSense enable_global_time must be a boolean")
        if not isinstance(frame_id, str) or not frame_id.strip():
            raise ValueError("RealSense frame_id must be nonempty")
        if camera_model not in (None, "d455", "l515"):
            raise ValueError("RealSense camera_model must be d455 or l515")
        if sdk_package_dir is not None and (not isinstance(sdk_package_dir, str) or not Path(sdk_package_dir).is_absolute()):
            raise ValueError("RealSense sdk_package_dir must be an absolute path to the pyrealsense2 package")
        if sdk_version is not None and (not isinstance(sdk_version, str) or not sdk_version.strip()):
            raise ValueError("RealSense sdk_version must be a nonempty string")
        if camera_model == "d455":
            if sdk_package_dir is not None:
                raise ValueError("the D455 profile uses pyrealsense2 from the active Python environment")
            sdk_version = sdk_version or "2.56.5.9235"
        if camera_model == "l515":
            if sdk_package_dir is None or sdk_version not in (None, "2.54.2.5684"):
                raise ValueError("the L515 profile requires sdk_package_dir for pyrealsense2 2.54.2.5684")
            if frame_id != "l515_color_optical_frame":
                raise ValueError("the L515 profile requires frame_id: l515_color_optical_frame")
            sdk_version = "2.54.2.5684"
        if sdk_package_dir is not None and sdk_version is None:
            raise ValueError("RealSense sdk_package_dir requires an exact sdk_version")
        if type(startup_hardware_reset) is not bool:
            raise ValueError("RealSense startup_hardware_reset must be a boolean")
        if startup_hardware_reset and serial is None:
            raise ValueError("RealSense hardware reset requires an explicitly configured serial")
        for name, value in (("startup_warmup_frames", startup_warmup_frames), ("startup_attempts", startup_attempts),
                            ("hardware_reset_max_attempts", hardware_reset_max_attempts)):
            if type(value) is not int or value <= 0:
                raise ValueError(f"RealSense {name} must be a positive integer")
        if not math.isfinite(startup_frame_timeout_s) or startup_frame_timeout_s <= 0:
            raise ValueError("RealSense startup_frame_timeout_s must be finite and positive")
        if not math.isfinite(startup_retry_delay_s) or startup_retry_delay_s < 0:
            raise ValueError("RealSense startup_retry_delay_s must be finite and nonnegative")
        if not math.isfinite(hardware_reset_settle_s) or hardware_reset_settle_s < 0:
            raise ValueError("RealSense hardware_reset_settle_s must be finite and nonnegative")
        if not math.isfinite(hardware_reset_reconnect_timeout_s) or hardware_reset_reconnect_timeout_s <= 0:
            raise ValueError("RealSense hardware_reset_reconnect_timeout_s must be finite and positive")
        self.serial = serial
        self.width = width if color_width is None else color_width
        self.height = height if color_height is None else color_height
        self.depth_width = width if depth_width is None else depth_width
        self.depth_height = height if depth_height is None else depth_height
        self.fps = fps
        self.camera_model = camera_model
        self.sdk_package_dir = Path(sdk_package_dir) if sdk_package_dir is not None else None
        self.sdk_version = sdk_version
        self.color_format = color_format
        self.min_depth_m, self.max_depth_m = min_depth_m, max_depth_m
        self.max_pair_skew_ms = max_pair_skew_ms
        self.enable_global_time = enable_global_time
        self.frame_id = frame_id
        self.startup_warmup_frames = startup_warmup_frames
        self.startup_frame_timeout_s = startup_frame_timeout_s
        self.startup_attempts = startup_attempts
        self.startup_retry_delay_s = startup_retry_delay_s
        if type(reset_before_stream) is not bool or (reset_before_stream and not startup_hardware_reset):
            raise ValueError("reset_before_stream requires enabled startup_hardware_reset")
        self._reset_first = reset_before_stream
        self._reset_limit = min(hardware_reset_max_attempts, startup_attempts - 1) if startup_hardware_reset else 0
        if reset_before_stream:
            self._reset_limit = 1
        self._reset_settle_s = hardware_reset_settle_s
        self._reset_reconnect_timeout_s = hardware_reset_reconnect_timeout_s
        self.startup_metrics: dict[str, Any] = {
            "status": "not_started", "attempt_count": 0, "attempts": [], "failure_reason": None,
            "hardware_reset_enabled": startup_hardware_reset, "hardware_reset_count": 0, "hardware_resets": [],
            "global_time": {"requested": enable_global_time, "options_applied": False},
        }
        self._stop_requested = threading.Event()
        self._lock = threading.Lock()
        self._stream: _Stream | None = None

    @property
    def startup_retry_budget_s(self) -> float:
        return (self.startup_attempts * self.startup_frame_timeout_s
                + (self.startup_attempts - 1) * self.startup_retry_delay_s
                + self._reset_limit * (self._reset_settle_s + self._reset_reconnect_timeout_s))

    def start(self) -> None:
        if self._stop_requested.is_set():
            raise RuntimeError("use a new RealSense backend after stopping")
        if self._stream is not None:
            return
        metrics = self.startup_metrics
        metrics["status"] = "starting"
        log.info("RealSense startup hardware reset enabled=%s; reset limit=%d",
                 metrics["hardware_reset_enabled"], self._reset_limit)
        try:
            self._start_with_recovery()
        except Exception as exc:
            metrics.update(status="failed", failure_reason=str(exc))
            raise
        finally:
            if metrics["status"] == "starting":
                metrics["status"] = "cancelled"
            results = {record["attempt"]: record["status"] for record in metrics["attempts"]}
            for record in metrics["hardware_resets"]:
                record["validation_status"] = results.get(record["validation_attempt"])
            log.info("RealSense startup %s: attempts=%d hardware_resets=%d failure=%s",
                     metrics["status"], metrics["attempt_count"], metrics["hardware_reset_count"], metrics["failure_reason"])

    def _start_with_recovery(self) -> None:
        rs, sdk = load_realsense_sdk(self.sdk_package_dir, self.sdk_version)
        self.startup_metrics["sdk"] = sdk
        log.info("RealSense SDK %s at %s (%s)", sdk["version"], sdk["module_path"], sdk["python_abi"])

        if self._reset_first and not self._stop_requested.is_set():
            self._reset_and_reconnect(rs, 0)
        for epoch in range(self.startup_attempts):
            if self._stop_requested.is_set():
                return
            attempt = epoch + 1
            record = {"attempt": attempt, "status": "starting"}
            self.startup_metrics["attempts"].append(record)
            self.startup_metrics["attempt_count"] = attempt
            log.info("RealSense startup attempt %d/%d", attempt, self.startup_attempts)
            try:
                ready = self._start_attempt(rs, epoch)
            except TimeoutError as exc:
                reason = str(exc)
                record.update(status="timed_out", reason=reason)
                log.warning("RealSense startup attempt %d/%d timed out: %s", attempt, self.startup_attempts, reason)
                if attempt == self.startup_attempts:
                    raise TimeoutError(f"RealSense startup failed after {attempt} attempts: {exc}") from exc
                reset = (isinstance(exc, _WarmupTimeout) and exc.no_sdk_frames
                         and self.startup_metrics["hardware_reset_count"] < self._reset_limit)
            except KeyboardInterrupt:
                record["status"] = "cancelled"
                log.info("RealSense startup attempt %d/%d cancelled", attempt, self.startup_attempts)
                raise
            except Exception as exc:
                record.update(status="failed", reason=str(exc))
                log.error("RealSense startup attempt %d/%d failed: %s", attempt, self.startup_attempts, exc)
                raise
            else:
                record["status"] = self.startup_metrics["status"] = "ready" if ready else "cancelled"
                return
            # Leave the timeout handler before resetting so its traceback releases the failed SDK session.
            if reset:
                if self._stop_requested.is_set():
                    return
                self._reset_and_reconnect(rs, attempt)
                continue
            if self._stop_requested.wait(self.startup_retry_delay_s):
                log.info("RealSense startup cancelled before the next attempt")
                return

    def _devices_with_serial(self, rs, context):
        info = rs.camera_info.serial_number
        return [device for device in context.query_devices()
                if device.supports(info) and device.get_info(info) == self.serial]

    def _request_reset(self, rs, record: dict) -> None:
        context = rs.context()
        devices = self._devices_with_serial(rs, context)
        if len(devices) != 1:
            raise RuntimeError(f"hardware reset requires one device with the configured serial, found {len(devices)}")
        if self._stop_requested.is_set():
            return
        device, = devices
        self._check_model(rs, device)
        record["requested"] = True
        self.startup_metrics["hardware_reset_count"] += 1
        log.warning("Hardware reset requested: count=%d, completed attempts=%d, reason=%s",
                    self.startup_metrics["hardware_reset_count"], record["after_attempt"], record["trigger"])
        device.hardware_reset()
        record["submitted"] = True
        log.info("Hardware reset submitted; waiting for the configured camera")

    def _reset_and_reconnect(self, rs, attempt: int) -> None:
        record = {"after_attempt": attempt, "trigger": "no_sdk_frame" if attempt else "before_stream",
                  "requested": False, "submitted": False,
                  "reconnected": False, "reconnect_wait_s": None, "validation_attempt": None, "failure_reason": None}
        self.startup_metrics["hardware_resets"].append(record)
        try:
            self._request_reset(rs, record)
            if not record["submitted"]:
                return
            started = time.monotonic()
            try:
                if self._stop_requested.wait(self._reset_settle_s):
                    return
                deadline = time.monotonic() + self._reset_reconnect_timeout_s
                last_error = None
                while not self._stop_requested.is_set() and time.monotonic() < deadline:
                    try:
                        matches = len(self._devices_with_serial(rs, rs.context()))
                    except RuntimeError as exc:
                        last_error = str(exc)
                    else:
                        if self._stop_requested.is_set():
                            return
                        if matches == 1 and time.monotonic() <= deadline:
                            record.update(reconnected=True, validation_attempt=attempt + 1)
                            log.info("Camera reconnected: configured serial found; validating startup attempt %d", attempt + 1)
                            return
                        if matches > 1:
                            raise RuntimeError("multiple cameras returned the configured serial after reset")
                    self._stop_requested.wait(min(0.25, max(0, deadline - time.monotonic())))
                if not self._stop_requested.is_set():
                    details = f"; last SDK error: {last_error}" if last_error else ""
                    raise TimeoutError(f"configured camera did not reappear within {self._reset_reconnect_timeout_s:g} s "
                                       f"after reset settling{details}")
            finally:
                record["reconnect_wait_s"] = time.monotonic() - started
                log.info("RealSense hardware reset wait: %.3f s; reconnected=%s",
                         record["reconnect_wait_s"], record["reconnected"])
        except Exception as exc:
            record["failure_reason"] = str(exc)
            log.error("RealSense hardware reset recovery failed: %s", exc)
            raise RuntimeError(f"RealSense hardware reset recovery failed: {exc}") from exc

    def _check_model(self, rs, device) -> None:
        if self.camera_model is not None and self.camera_model not in device.get_info(rs.camera_info.name).lower():
            raise ValueError(f"active RealSense device is not the requested {self.camera_model} model")

    def _request_global_time(self, rs, device) -> None:
        option = getattr(getattr(rs, "option", None), "global_time_enabled", None)
        sensors = {"rgb": device.first_color_sensor(), "depth": device.first_depth_sensor()}
        supported = {name: option is not None and sensor.supports(option) for name, sensor in sensors.items()}
        metrics = self.startup_metrics["global_time"]
        metrics.update(supported=supported, options_applied=False)
        if not all(supported.values()):
            log.warning("RealSense Global Time requires support from both sensors; supported=%s", supported)
            return
        for name, sensor in sensors.items():
            try:
                sensor.set_option(option, 1.0)
            except RuntimeError as exc:
                raise RuntimeError(f"could not enable RealSense Global Time on the {name} sensor: {exc}") from exc
        metrics["options_applied"] = True
        log.info("RealSense Global Time options set on RGB and depth; checking actual frame domains")

    def _start_attempt(self, rs, epoch: int) -> bool:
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
        if serials.count(serial) != 1:
            raise RuntimeError("multiple RealSense cameras returned the configured serial")

        pipeline = rs.pipeline(context)
        config = rs.config()
        config.enable_device(serial)
        config.enable_stream(rs.stream.color, self.width, self.height,
                             getattr(rs.format, self.color_format), self.fps)
        config.enable_stream(rs.stream.depth, self.depth_width, self.depth_height, rs.format.z16, self.fps)
        published = False
        cleanup = ExitStack()
        profile_started = False
        try:
            if self.enable_global_time:
                self.startup_metrics["global_time"] = {"requested": True, "options_applied": False}
                # The SDK caches the resolved profile for the subsequent pipeline.start().
                device = config.resolve(rs.pipeline_wrapper(pipeline)).get_device()
                self._check_model(rs, device)
                self._request_global_time(rs, device)
            profile = pipeline.start(config)
            profile_started = True
            cleanup.callback(pipeline.stop)
            device = profile.get_device()
            self._check_model(rs, device)
            color = profile.get_stream(rs.stream.color).as_video_stream_profile()
            depth = profile.get_stream(rs.stream.depth).as_video_stream_profile()
            intr = color.get_intrinsics()
            depth_intr = depth.get_intrinsics()
            K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]],
                         dtype=np.float32)
            if (intr.width, intr.height) != (self.width, self.height):
                raise ValueError("active RealSense color dimensions differ from requested profile")
            if (depth_intr.width, depth_intr.height) != (self.depth_width, self.depth_height):
                raise ValueError("active RealSense depth dimensions differ from requested profile")
            if not np.isfinite(K).all() or min(intr.fx, intr.fy) <= 0:
                raise ValueError("invalid RealSense color intrinsics")
            sensor = device.first_depth_sensor()
            if self.camera_model == "l515":
                self.startup_metrics["min_distance"] = _configure_l515_distance(rs, sensor, cleanup)
            scale = sensor.get_depth_scale()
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
            host_domains = (rs.timestamp_domain.global_time, rs.timestamp_domain.system_time)
            # Only these pair domains currently have an established common time base.
            stream = _Stream(
                pipeline, device, rs.align(rs.stream.color), serial, K, maps, scale,
                depth_axis_on_rays, offset, host_clock_domains=host_domains,
                comparable_pair_domains=host_domains, epoch=epoch, sdk=rs, depth_from_color=extrinsics, cleanup=cleanup,
            )
            rejects = self._warm_up(stream)
            with self._lock:
                if not self._stop_requested.is_set():
                    self._stream = stream
                    published = True
            if published:
                if stream.last_times is not None:
                    self.startup_metrics["warmup_timestamp_domain"] = str(stream.last_times[0])
                self.startup_metrics["profile"] = {
                    "camera_model": self.camera_model, "rgb_shape": [intr.height, intr.width, 3],
                    "raw_depth_shape": [depth_intr.height, depth_intr.width],
                    "aligned_depth_shape": [intr.height, intr.width], "fps": color.fps(),
                    "color_distortion": str(intr.model), "depth_scale_m": scale,
                }
                log.info("Camera ready: RealSense startup attempt %d/%d ready: %d consecutive valid RGB-D frames; rejected=%s",
                         epoch + 1, self.startup_attempts, self.startup_warmup_frames, rejects)
                log.info("RealSense %s at %sx%s @ %s Hz (%s), K=%s, distortion=%s %s, depth_scale=%s m/unit",
                         serial, intr.width, intr.height, color.fps(), self.color_format, K.tolist(),
                         intr.model, list(intr.coeffs), scale)
            else:
                log.info("RealSense startup attempt %d/%d cancelled; rejected=%s",
                         epoch + 1, self.startup_attempts, rejects)
            return published
        except TimeoutError:
            raise
        except Exception as exc:
            raise RuntimeError(f"RealSense {serial} failed to start: {exc}") from exc
        finally:
            if not published:
                # stop() can race initialization. Only the thread that owns the
                # local pipeline closes it until initialization publishes it.
                if profile_started:
                    cleanup.close()
                else:
                    with suppress(RuntimeError):
                        pipeline.stop()

    def _warm_up(self, stream: _Stream) -> dict[str, int]:
        deadline = time.monotonic() + self.startup_frame_timeout_s
        rejects: Counter[str] = Counter()
        streak = longest = 0
        last_error = None
        while not self._stop_requested.is_set():
            if time.monotonic() >= deadline:
                details = f"; last frame validation error: {last_error}" if last_error else ""
                raise _WarmupTimeout(f"no stable RGB-D stream within {self.startup_frame_timeout_s:g} s "
                                     f"(longest streak {longest}/{self.startup_warmup_frames}; "
                                     f"rejected={dict(rejects)}){details}",
                                     no_sdk_frames=longest == 0 and set(rejects) == {"no_sdk_frame"})
            frames = self._poll_frames(stream)
            if frames:
                try:
                    result = self._convert(stream, frames, time.monotonic_ns())
                except (ValueError, OverflowError) as exc:
                    result = "invalid_frame"
                    last_error = str(exc)
                if isinstance(result, RGBDFrame):
                    streak += 1
                    longest = max(longest, streak)
                    if streak == self.startup_warmup_frames and time.monotonic() <= deadline:
                        break
                    continue
                rejects[result] += 1
                streak = 0
            else:
                # Empty SDK polls are expected between frames at the configured FPS.
                rejects["no_sdk_frame"] += 1
            self._stop_requested.wait(min(0.005, max(0, deadline - time.monotonic())))
        return dict(rejects)

    @staticmethod
    def _poll_frames(stream: _Stream):
        try:
            return stream.pipeline.poll_for_frames()
        except RuntimeError as exc:
            raise RuntimeError(f"RealSense {stream.serial} frame poll failed: {exc}") from exc

    def read(self, timeout_s: float) -> RGBDFrame | None:
        capture = self._read_valid_pair(timeout_s)
        return capture[0] if capture is not None else None

    def read_raw_depth_cloud(self, timeout_s: float) -> tuple[np.ndarray, np.ndarray] | None:
        """Return owned depth-optical XYZ metres and the factory color-from-depth transform."""
        capture = self._read_valid_pair(timeout_s)
        if capture is None:
            return None
        _, stream, frames = capture
        calculator = stream.sdk.pointcloud()
        cloud = calculator.calculate(frames.get_depth_frame())
        vertices = np.array(cloud.get_vertices(3), dtype=np.float32, copy=True)
        if vertices.shape != (self.depth_height, self.depth_width, 3):
            raise ValueError("RealSense point cloud dimensions must match the raw depth grid")
        depth_from_color = np.eye(4)
        depth_from_color[:3, :3] = np.asarray(stream.depth_from_color.rotation).reshape(3, 3, order="F")
        depth_from_color[:3, 3] = stream.depth_from_color.translation
        return vertices, np.linalg.inv(depth_from_color)

    def _read_valid_pair(self, timeout_s: float) -> tuple[RGBDFrame, _Stream, Any] | None:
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
                frames = self._poll_frames(stream)
            if frames:
                frame = self._convert(stream, frames, time.monotonic_ns())
                if isinstance(frame, RGBDFrame):
                    return None if self._stop_requested.is_set() else (frame, stream, frames)
                if frame == "old_frame_number":
                    raise RuntimeError(f"RealSense {stream.serial} frame numbering restarted")
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                if not self._stop_requested.is_set() and not stream.device.is_connected():
                    raise RuntimeError(f"RealSense {stream.serial} disconnected")
                return None
            self._stop_requested.wait(min(remaining, 0.005))
        return None

    def _convert(self, stream: _Stream, frames, acquisition_ns: int) -> RGBDFrame | str:
        color, raw_depth = frames.get_color_frame(), frames.get_depth_frame()
        if not color:
            return "missing_rgb"
        if not raw_depth:
            return "missing_depth"
        numbers = color.get_frame_number(), raw_depth.get_frame_number()
        if stream.last_numbers is not None:
            if any(number < last for number, last in zip(numbers, stream.last_numbers)):
                return "old_frame_number"
            if any(number == last for number, last in zip(numbers, stream.last_numbers)):
                return "duplicate_frame"
        domains = color.get_frame_timestamp_domain(), raw_depth.get_frame_timestamp_domain()
        if domains != stream.last_domains:
            comparable = domains[0] == domains[1] and domains[0] in stream.comparable_pair_domains
            log.info("RealSense %s timestamp domains: color=%s depth=%s; RGB-D skew %s",
                     stream.serial, *domains, "comparable" if comparable else "unverified")
            stream.last_domains = domains
        if domains[0] != domains[1]:
            return "timestamp_domain_mismatch"
        color_ms, depth_ms = color.get_timestamp(), raw_depth.get_timestamp()
        if not all(math.isfinite(ms) and ms > 0 for ms in (color_ms, depth_ms)):
            return "invalid_timestamp"
        if stream.last_times is not None:
            domain, last_color_ms, last_depth_ms = stream.last_times
            if domains[0] == domain and (color_ms <= last_color_ms or depth_ms <= last_depth_ms):
                return "old_timestamp"
        skew = abs(color_ms - depth_ms) if domains[0] in stream.comparable_pair_domains else None
        if skew is not None and skew > self.max_pair_skew_ms:
            return "timestamp_skew"
        timestamp_ns = round(color_ms * 1_000_000) if domains[0] in stream.host_clock_domains else None

        depth_frame = stream.align.process(frames).get_depth_frame()
        if not depth_frame:
            return "missing_aligned_depth"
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
            frame_number=numbers[0],
            timestamp_ns=timestamp_ns,
            frame_id=self.frame_id,
            acquisition_monotonic_ns=acquisition_ns,
            stream_epoch=stream.epoch,
        )
        stream.last_numbers = numbers
        stream.last_times = domains[0], color_ms, depth_ms
        stream.last_pair_skew_ms = skew
        return frame

    def last_pair_metadata(self) -> tuple[int, int, float | None, str]:
        """Return source counters, comparable skew and domain after a read on this thread."""
        stream = self._stream
        if stream is None or stream.last_numbers is None or stream.last_times is None:
            raise RuntimeError("no validated RealSense frameset is available")
        return (*stream.last_numbers, stream.last_pair_skew_ms, str(stream.last_times[0]))

    def stop(self) -> None:
        self._stop_requested.set()
        with self._lock:
            stream, self._stream = self._stream, None
        if stream is not None:
            stream.cleanup.close()


def create_camera(options: Mapping[str, Any]) -> RealSenseCameraBackend:
    return RealSenseCameraBackend(**options)
