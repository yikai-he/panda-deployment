"""Shared, diagnostic-only adapter from validated object poses to the filter."""

from __future__ import annotations

import json
import logging
import time
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import fields
from pathlib import Path
from typing import TextIO

import numpy as np
import yaml

from panda_deployment.perception.interfaces import ObjectPoseEstimate, RGBDFrame, TrackingStatus
from .kalman import KalmanSettings, PositionKalmanFilter

LOG_NAME = "state_estimation.jsonl"
REGISTRATION_STATUSES = (TrackingStatus.REGISTERED, TrackingStatus.REREGISTERED)
log = logging.getLogger(__name__)


def load_settings(path: Path | None) -> tuple[str, KalmanSettings]:
    values = {} if path is None else yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(values, dict):
        raise ValueError("state estimation configuration must be a YAML mapping")
    mode = values.pop("mode", "disabled")
    if mode not in ("disabled", "shadow"):
        raise ValueError("state estimation mode must be disabled or shadow")
    return mode, KalmanSettings(**values)


def settings_record(settings: KalmanSettings) -> dict:
    values = {field.name: getattr(settings, field.name) for field in fields(settings)}
    return {key: value.tolist() if isinstance(value, np.ndarray) else value for key, value in values.items()}


class ShadowPositionEstimator:
    def __init__(self, settings: KalmanSettings, *, live: bool) -> None:
        self.filter = PositionKalmanFilter(settings)
        self.timestamp_source = "host_acquisition_monotonic_ns" if live else "recorded_capture_ns"
        self.live = live
        self.stream: tuple[str, int, str] | None = None

    def reset(self) -> None:
        """Begin another episode, including when its frame ID and epoch are reused."""
        self.filter.reset()
        self.stream = None

    def process(self, frame: RGBDFrame, pose: ObjectPoseEstimate) -> dict:
        stream = (frame.frame_id, frame.stream_epoch, pose.object_id)
        stream_reset = self.stream != stream
        boundary = "stream_started" if self.stream is None else "stream_changed"
        if stream_reset:
            self.filter.reset()
            self.stream = stream
        stamp = frame.acquisition_monotonic_ns if self.live else frame.timestamp_ns
        position = None if not pose.valid or pose.T_frame_object is None else pose.T_frame_object[:3, 3]
        started = time.perf_counter_ns()
        if position is None:
            estimate = self.filter.predict(stamp)
        else:
            estimate = self.filter.update(position, stamp, reinitialize=pose.status in REGISTRATION_STATUSES)
        elapsed_ms = (time.perf_counter_ns() - started) / 1e6
        result = estimate.record()
        if stream_reset and result["reset_reason"] in (None, "registration"):
            result["reset_reason"] = boundary
        result.update(
            mode="shadow", timestamp_source=self.timestamp_source, stream_reset=stream_reset,
            frame_id=frame.frame_id, stream_epoch=int(frame.stream_epoch), frame_number=int(frame.frame_number),
            object_id=pose.object_id, raw_pose_valid=pose.valid, raw_pose_status=pose.status.value,
            raw_pose_failure_reason=pose.failure_reason,
            raw_position_m=position.tolist() if position is not None and np.isfinite(position).all() else None,
            compute_ms=elapsed_ms,
        )
        if position is None and estimate.measurement_status == "missing":
            result.update(measurement_status="perception_rejected", reason=pose.failure_reason or pose.status.value)
        return result


class ShadowLog:
    def __init__(self, estimator: ShadowPositionEstimator, stream: TextIO) -> None:
        self.estimator, self.stream = estimator, stream
        self.first = True
        self.failed = False

    def record(self, frame: RGBDFrame, pose: ObjectPoseEstimate) -> None:
        if self.failed:
            return
        try:
            row = self.estimator.process(frame, pose)
            if self.first:
                row["settings"] = settings_record(self.estimator.filter.settings)
            self.stream.write(json.dumps(row, allow_nan=False) + "\n")
            self.stream.flush()
            self.first = False
        except (OSError, ValueError) as exc:
            self.failed = True
            log.error("State estimation diagnostics stopped: %s", exc)


@contextmanager
def open_shadow_log(path: Path | None, output_dir: Path, *, live: bool) -> Iterator[ShadowLog | None]:
    if path is None:
        yield None
        return
    mode, settings = load_settings(path)
    if mode == "disabled":
        yield None
        return
    if not live:
        for name in ("poses.npy", "poses.csv", "metrics.json", "config.yaml", "poses", "tracking.mp4",
                     "reproducibility_manifest.json"):
            target = output_dir / name
            if target.exists() or target.is_symlink():
                raise FileExistsError(f"shadow replay requires fresh outputs: {target}")
    stream = (output_dir / LOG_NAME).open("x", encoding="utf-8")
    try:
        yield ShadowLog(ShadowPositionEstimator(settings, live=live), stream)
    finally:
        try:
            stream.close()
        except OSError as exc:
            log.error("Could not finish state estimation diagnostics: %s", exc)
