#!/usr/bin/env python3
"""Run YOLO-Seg + FoundationPose on a pluggable live RGB-D camera backend."""

from __future__ import annotations

import argparse
import importlib
import json
import logging
import math
import os
import sys
import time
from collections import Counter, deque
from collections.abc import Callable, Mapping
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import suppress
from functools import partial
from pathlib import Path
from typing import Any, TextIO

import numpy as np
import yaml

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from panda_deployment.legacy.inference import PolicySession
from panda_deployment.perception.runtime import (
    build_pipeline,
    process_frame_timed,
    result_record,
)
from panda_deployment.perception.sources import CameraBackend, LiveFrameSource
from panda_deployment.perception.state_estimation import ShadowLog, open_shadow_log
from panda_deployment.perception.visualization import box_corners, draw_live_pose_view


def arguments(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument(
        "--backend",
        required=True,
        metavar="MODULE:FACTORY",
        help="lazy camera factory accepting the live.camera config mapping",
    )
    parser.add_argument("--backend-config", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--show", action="store_true", help="display live CAD pose and telemetry")
    parser.add_argument("--save-visualization", action="store_true", help="record the live CAD pose and telemetry")
    parser.add_argument("--video-fps", type=float, default=10.0, help="constant video playback FPS (default: 10)")
    parser.add_argument("--max-frames", type=int)
    parser.add_argument("--policy-config", type=Path, help="enable diagnostic policy inference")
    parser.add_argument("--state-estimation-config", type=Path, help="optional position-estimation diagnostics")
    return parser.parse_args(argv)


def load_backend(
    specification: str, options: Mapping[str, Any]
) -> CameraBackend:
    """Load an optional camera plugin only after command-line parsing."""
    module_name, separator, factory_name = specification.partition(":")
    if not separator or not module_name or not factory_name:
        raise ValueError("backend must use MODULE:FACTORY syntax")
    module = importlib.import_module(module_name)
    factory: Callable[[Mapping[str, Any]], CameraBackend] = getattr(
        module, factory_name
    )
    backend = factory(options)
    for method in ("start", "read", "stop"):
        if not callable(getattr(backend, method, None)):
            raise TypeError(f"camera backend has no callable {method}()")
    return backend


def _backend_options(config: Mapping[str, Any], path: Path | None) -> dict[str, Any]:
    options = dict(config.get("live", {}).get("camera", {}))
    if path is not None:
        with path.open(encoding="utf-8") as stream:
            override = yaml.safe_load(stream) or {}
        if not isinstance(override, dict):
            raise ValueError("backend config must contain a YAML mapping")
        options.update(override)
    return options


def _check_gui(cv2) -> None:
    gui = next((line.split(":", 1)[1].strip() for line in cv2.getBuildInformation().splitlines()
                if line.strip().startswith("GUI:")), "")
    if gui.upper() == "NONE":
        raise RuntimeError("OpenCV GUI unavailable in this build. Omit --show to run headless.")
    if sys.platform.startswith("linux"):
        # On Linux Qt can abort before Python sees an exception if DISPLAY is
        # unset, unreachable, or unauthorized. Test the X connection first.
        from ctypes import CDLL, c_char_p, c_void_p

        if not os.environ.get("DISPLAY"):
            raise RuntimeError("OpenCV --show requires an X11/XWayland display (DISPLAY).")
        try:
            x11 = CDLL("libX11.so.6")
        except OSError as exc:
            raise RuntimeError("OpenCV --show requires an available X11 client library.") from exc
        x11.XInitThreads()
        x11.XOpenDisplay.argtypes = [c_char_p]
        x11.XOpenDisplay.restype = c_void_p
        x11.XCloseDisplay.argtypes = [c_void_p]
        display = x11.XOpenDisplay(None)
        if display is None:
            raise RuntimeError("OpenCV --show cannot open DISPLAY. Check desktop or X11 forwarding access.")
        x11.XCloseDisplay(display)


class _LivePreview:
    """Keep HighGUI on the main thread and share only the latest processed frame."""

    title = "Panda live object pose / Q or Esc to exit"

    def __init__(self) -> None:
        import cv2

        _check_gui(cv2)
        self.cv2 = cv2
        self._pending: deque[np.ndarray | Callable[[], np.ndarray]] = deque(maxlen=1)
        try:
            cv2.namedWindow(self.title, cv2.WINDOW_NORMAL)
            waiting = np.full((220, 520, 3), 24, dtype=np.uint8)
            cv2.putText(waiting, "Waiting for RGB-D", (16, 36), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (235, 235, 235), 1, cv2.LINE_AA)
            cv2.imshow(self.title, waiting)
            if cv2.getWindowProperty(self.title, cv2.WND_PROP_VISIBLE) < 0:
                raise RuntimeError("the HighGUI backend cannot report window visibility")
        except (RuntimeError, cv2.error) as exc:
            self.close()
            raise RuntimeError(f"OpenCV GUI unavailable for --show: {exc}") from exc

    def publish(self, view: np.ndarray | Callable[[], np.ndarray]) -> None:
        self._pending.append(view)

    def run(self, session: Future) -> None:
        cv2 = self.cv2
        while True:
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                return
            try:
                if cv2.getWindowProperty(self.title, cv2.WND_PROP_VISIBLE) < 1:
                    return
            except cv2.error:
                # Qt can report a deleted window as an error instead of -1.
                return
            completed = session.done()
            if self._pending:
                view = self._pending.popleft()
                cv2.imshow(self.title, view() if callable(view) else view)
                if completed:
                    cv2.waitKey(1)
            if completed:
                return
            time.sleep(0.01)

    def close(self) -> None:
        with suppress(self.cv2.error):
            self.cv2.destroyWindow(self.title)


def _run_live(
    args: argparse.Namespace,
    config: Mapping[str, Any],
    source: LiveFrameSource,
    output: TextIO,
    preview: _LivePreview | None = None,
    shadow: ShadowLog | None = None,
) -> dict[str, Any]:
    counts: Counter[str] = Counter()
    timing_counts: Counter[str] = Counter()
    timing_totals: Counter[str] = Counter()
    writer = None
    interrupted = False
    fatal_error = None
    video = None
    if args.save_visualization:
        video = {"file": "live_tracking.mp4", "fourcc": "mp4v", "playback_fps": args.video_fps,
                 "frames_written": 0, "width": None, "height": None}
    policy = None
    corners = None
    completions: deque[float] = deque(maxlen=31)
    try:
        if source.start():
            policy = PolicySession(args.policy_config, live=True) if args.policy_config else None
            if policy is not None and policy.setup_error:
                print(f"Policy setup failed: {policy.setup_error}", file=sys.stderr)
            if video is not None:
                import cv2
            if preview is not None or video is not None:
                import trimesh

                mesh = trimesh.load(config["models"]["mesh"], force="mesh")
                corners = box_corners(mesh.bounds)
            pipeline = build_pipeline(config, args.output)
            synchronize = getattr(pipeline.estimator, "synchronize", None)
        for frame in source:
            frame_age_ms = (
                None
                if frame.acquisition_monotonic_ns is None
                else (time.monotonic_ns() - frame.acquisition_monotonic_ns) / 1_000_000
            )
            result, inference_ms, end_to_end_ms = process_frame_timed(
                pipeline, frame, synchronize=synchronize,
            )
            record = result_record(frame, result, pipeline, inference_ms, end_to_end_ms=end_to_end_ms)
            record["frame_age_at_inference_start_ms"] = frame_age_ms
            if policy is not None:
                record["policy"] = policy.process(frame, result)
            counts[result.status.value] += 1
            counts["valid"] += int(result.valid)
            counts["recovery_attempts"] += int(record["recovery_attempted"])
            counts["recovery_successes"] += int(record["recovery_success"])
            for name, value in (
                ("inference_ms", inference_ms),
                ("end_to_end_ms", end_to_end_ms),
                ("frame_age_at_inference_start_ms", frame_age_ms),
            ):
                if value is not None:
                    timing_totals[name] += value
                    timing_counts[name] += 1
            processed = timing_counts["inference_ms"]
            if corners is not None or policy is not None:
                completions.append(time.monotonic())
            elapsed = completions[-1] - completions[0] if completions else 0
            fps = (len(completions) - 1) / elapsed if elapsed > 0 else None
            if policy is not None:
                record["processing_fps"] = fps
            try:
                if corners is not None:
                    render = partial(
                        draw_live_pose_view, frame, record, corners,
                        fps=fps,
                        valid_count=counts["valid"], processed=processed,
                        recovery_successes=counts["recovery_successes"],
                        recovery_attempts=counts["recovery_attempts"],
                    )
                    view: np.ndarray | Callable[[], np.ndarray] = render
                    if video is not None:
                        record["video_frame_index"] = None
                        view = render()
                        height, width = view.shape[:2]
                        if writer is None:
                            writer = cv2.VideoWriter(
                                str(args.output / video["file"]),
                                cv2.VideoWriter_fourcc(*video["fourcc"]),
                                video["playback_fps"], (width, height),
                            )
                            if not writer.isOpened():
                                raise RuntimeError("could not open visualization video writer (MP4/mp4v)")
                            video.update(width=width, height=height)
                        if (width, height) != (video["width"], video["height"]):
                            raise RuntimeError("visualization size changed during recording")
                        writer.write(view)
                        record["video_frame_index"] = video["frames_written"]
                        video["frames_written"] += 1
            finally:
                output.write(json.dumps(record, allow_nan=False) + "\n")
                output.flush()
            if preview is not None:
                # The writer has returned and neither consumer modifies the BGR array.
                # In GUI-only mode defer rendering until the preview selects a frame.
                preview.publish(view)
            if shadow is not None:
                shadow.record(frame, result)
            print(
                f"frame={frame.frame_number} status={result.status.value} "
                f"valid={result.valid} inference_ms={inference_ms:.1f} "
                f"frame_age_ms={frame_age_ms if frame_age_ms is not None else 'n/a'}"
            )
            if args.max_frames is not None and processed >= args.max_frames:
                break
    except KeyboardInterrupt:
        interrupted = True
        print("interrupted; closing camera", file=sys.stderr)
    except Exception as exc:
        fatal_error = f"{type(exc).__name__}: {exc}"
        print(f"live perception failed: {fatal_error}", file=sys.stderr)
    finally:
        try:
            source.close()
        except Exception as exc:
            cleanup_error = f"{type(exc).__name__}: {exc}"
            fatal_error = f"{fatal_error}; {cleanup_error}" if fatal_error else cleanup_error
            print(f"camera cleanup failed: {cleanup_error}", file=sys.stderr)
        if writer is not None:
            try:
                writer.release()
            except Exception as exc:
                cleanup_error = f"video writer cleanup failed: {exc}"
                fatal_error = f"{fatal_error}; {cleanup_error}" if fatal_error else cleanup_error
                print(cleanup_error, file=sys.stderr)

    processed = timing_counts["inference_ms"]
    metrics = {
        "processed_frames": processed,
        "valid_frames": counts["valid"],
        "invalid_frames": processed - counts["valid"],
        "dropped_camera_frames": source.dropped_frames,
        "recovery_attempts": counts["recovery_attempts"],
        "recovery_successes": counts["recovery_successes"],
        **{
            f"mean_{name}": timing_totals[name] / timing_counts[name] if timing_counts[name] else None
            for name in ("inference_ms", "end_to_end_ms", "frame_age_at_inference_start_ms")
        },
        "events": {
            key: value
            for key, value in sorted(counts.items())
            if key not in {"valid", "recovery_attempts", "recovery_successes"}
        },
        "interrupted": interrupted,
        "fatal_error": fatal_error,
    }
    if video is not None:
        metrics["video"] = video
    camera_startup = getattr(source.backend, "startup_metrics", None)
    if camera_startup is not None:
        metrics["camera_startup"] = camera_startup
    if policy is not None:
        metrics["policy"] = policy.metadata()
    return metrics


def main(argv: list[str] | None = None) -> int:
    args = arguments(argv)
    if args.max_frames is not None and args.max_frames <= 0:
        raise ValueError("--max-frames must be positive")
    if not math.isfinite(args.video_fps) or args.video_fps <= 0:
        raise ValueError("--video-fps must be finite and positive")
    with args.config.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    args.output.mkdir(parents=True, exist_ok=True)
    backend = load_backend(args.backend, _backend_options(config, args.backend_config))
    source_options = config.get("live", {}).get("source", {})
    source = LiveFrameSource(
        backend,
        read_timeout_s=float(source_options.get("read_timeout_s", 0.25)),
        retry_delay_s=float(source_options.get("retry_delay_s", 0.01)),
        startup_timeout_s=float(source_options.get("startup_timeout_s", 5.0)),
        shutdown_timeout_s=float(source_options.get("shutdown_timeout_s", 2.0)),
        no_frame_timeout_s=float(source_options.get("no_frame_timeout_s", 10.0)),
    )
    for name in ("config.yaml", "live_metrics.json", "live_tracking.mp4"):
        path = args.output / name
        if path.exists() or path.is_symlink():
            print(f"Live output already exists: {path}. Choose a new --output directory.", file=sys.stderr)
            return 1
    result_path = args.output / "live_results.jsonl"
    try:
        output = result_path.open("x", encoding="utf-8")
    except FileExistsError:
        print(f"Live output already exists: {result_path}. Choose a new --output directory.", file=sys.stderr)
        return 1
    with output, open_shadow_log(args.state_estimation_config, args.output, live=True) as shadow:
        preview = None
        if args.show:
            try:
                preview = _LivePreview()
            except Exception as exc:
                print(f"Cannot start live preview: {exc}", file=sys.stderr)
                return 1
        if preview is not None or args.save_visualization:
            display_error = None
            interrupted = False
            with ThreadPoolExecutor(max_workers=1, thread_name_prefix="live-perception") as worker:
                session = worker.submit(_run_live, args, config, source, output, preview, shadow)
                try:
                    if preview is None:
                        session.result()
                    else:
                        preview.run(session)
                except KeyboardInterrupt:
                    interrupted = True
                    print("interrupted; closing camera and finishing the current frame", file=sys.stderr)
                except Exception as exc:
                    if preview is None:
                        raise
                    display_error = f"OpenCV live preview failed: {exc}"
                    print(display_error, file=sys.stderr)
                finally:
                    source.request_stop()
                    if preview is not None:
                        preview.close()
                metrics = session.result()
            if display_error is not None:
                metrics["fatal_error"] = " | ".join(filter(None, (metrics["fatal_error"], display_error)))
            metrics["interrupted"] = metrics["interrupted"] or interrupted
        else:
            metrics = _run_live(args, config, source, output, shadow=shadow)
    with (args.output / "live_metrics.json").open("w", encoding="utf-8") as stream:
        json.dump(metrics, stream, indent=2)
    with (args.output / "config.yaml").open("w", encoding="utf-8") as stream:
        yaml.safe_dump(config, stream, sort_keys=False)
    return int(metrics["fatal_error"] is not None or bool(metrics.get("policy", {}).get("setup_error")))


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    raise SystemExit(main())
