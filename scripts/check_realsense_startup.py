#!/usr/bin/env python3
"""Check one RealSense startup and report JSON without loading perception models."""

import argparse
import json
import logging
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.perception.realsense import create_camera
from panda_deployment.perception.sources import LiveFrameSource


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path, help="perception YAML with live.camera settings")
    parser.add_argument("--serial", help="override live.camera.serial, for example with CAMERA_SERIAL from lab.env")
    args = parser.parse_args(argv)

    backend = source = None
    failure = None
    status = 0
    try:
        live = yaml.safe_load(args.config.read_text(encoding="utf-8")).get("live", {})
        options = dict(live.get("camera", {}))
        if args.serial is not None:
            options["serial"] = args.serial
        backend = create_camera(options)
        limits = live.get("source", {})
        source = LiveFrameSource(backend, startup_timeout_s=float(limits.get("startup_timeout_s", 5.0)),
                                 shutdown_timeout_s=float(limits.get("shutdown_timeout_s", 2.0)))
        source.start()
    except KeyboardInterrupt:
        status = 130
    except Exception as exc:
        failure = f"{type(exc).__name__}: {exc}"
        status = 1
    finally:
        if source is not None:
            try:
                source.close()
            except Exception as exc:
                failure = f"{failure}; cleanup failed: {exc}" if failure else f"camera cleanup failed: {exc}"
                if status != 130:
                    status = 1

    print(json.dumps({"camera_startup": backend.startup_metrics if backend is not None else None,
                      "fatal_error": failure, "interrupted": status == 130}, indent=2))
    return status


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    raise SystemExit(main())
