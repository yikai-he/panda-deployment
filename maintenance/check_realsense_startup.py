#!/usr/bin/env python3
"""Check one RealSense session and report JSON without loading perception models."""

import argparse
import json
import logging
import sys
from collections import Counter
from pathlib import Path
from statistics import median

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.perception.realsense import create_camera
from panda_deployment.perception.sources import LiveFrameSource


def capture_pairs(backend, count: int, timeout_s: float, report: dict) -> None:
    rgb_numbers, depth_numbers, skews = set(), set(), []
    domains: Counter[str] = Counter()
    coverage_sum = 0.0
    backend.start()
    for _ in range(count):
        frame = backend.read(timeout_s)
        if frame is None:
            raise TimeoutError(f"received {report['received']}/{count} RGB-D pairs; no next valid pair within {timeout_s:g} s")
        rgb_number, depth_number, skew, domain = backend.last_pair_metadata()
        rgb_numbers.add(rgb_number)
        depth_numbers.add(depth_number)
        domains[domain] += 1
        if skew is not None:
            skews.append(skew)
        coverage_sum += np.count_nonzero(frame.depth_m) / frame.depth_m.size
        received = report["received"] + 1
        report.update(received=received, rgb_shape=list(frame.rgb.shape),
                      aligned_depth_shape=list(frame.depth_m.shape),
                      unique_rgb_frames=len(rgb_numbers), unique_depth_frames=len(depth_numbers),
                      mean_nonzero_depth_coverage=coverage_sum / received)
    validation = "verified" if len(skews) == count else "partial" if skews else "unverified"
    report.update(timestamp_domains=dict(domains), sync_validation=validation,
                  comparable_pairs=len(skews), unverified_pairs=count - len(skews),
                  median_skew_ms=median(skews) if skews else None,
                  max_skew_ms=max(skews, default=None), max_pair_skew_ms=backend.max_pair_skew_ms,
                  pairs_within_threshold=sum(skew <= backend.max_pair_skew_ms for skew in skews))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path, help="perception YAML with live.camera settings")
    parser.add_argument("--camera", choices=("d455", "l515"), help="validate that the YAML matches the selected camera")
    parser.add_argument("--serial", help="override live.camera.serial, for example with CAMERA_SERIAL from lab.env")
    parser.add_argument("--frames", type=int, default=0, help="collect N additional pairs in the same session")
    parser.add_argument("--enable-global-time", action="store_true",
                        help="request SDK Global Time on both sensors for this session")
    args = parser.parse_args(argv)
    if args.frames < 0:
        parser.error("--frames must be nonnegative")

    backend = source = None
    capture = {"requested": args.frames, "received": 0} if args.frames else None
    failure = None
    status = 0
    try:
        live = yaml.safe_load(args.config.read_text(encoding="utf-8")).get("live", {})
        options = dict(live.get("camera", {}))
        if args.camera == "l515" and options.get("camera_model") != "l515":
            raise ValueError("--camera l515 requires live.camera.camera_model: l515")
        if args.camera == "d455" and (options.get("camera_model") not in (None, "d455")
                                      or options.get("sdk_package_dir") is not None):
            raise ValueError("--camera d455 requires the D455 profile and the active Python SDK")
        if args.serial is not None:
            options["serial"] = args.serial
        if args.enable_global_time:
            options["enable_global_time"] = True
        backend = create_camera(options)
        limits = live.get("source", {})
        if capture is not None:
            capture_pairs(backend, args.frames, float(limits.get("no_frame_timeout_s", 10.0)), capture)
        else:
            source = LiveFrameSource(backend, startup_timeout_s=float(limits.get("startup_timeout_s", 5.0)),
                                     shutdown_timeout_s=float(limits.get("shutdown_timeout_s", 2.0)))
            source.start()
    except KeyboardInterrupt:
        status = 130
    except Exception as exc:
        failure = f"{type(exc).__name__}: {exc}"
        status = 1
    finally:
        if backend is not None:
            try:
                if source is not None:
                    source.close()
                else:
                    backend.stop()
            except Exception as exc:
                failure = f"{failure}; cleanup failed: {exc}" if failure else f"camera cleanup failed: {exc}"
                if status != 130:
                    status = 1

    report = {"camera_startup": backend.startup_metrics if backend is not None else None,
              "fatal_error": failure, "interrupted": status == 130}
    if capture is not None:
        report["capture"] = capture
    print(json.dumps(report, indent=2))
    return status


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    raise SystemExit(main())
