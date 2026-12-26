"""Fit review candidates from offline measurements. No device I/O or activation."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment.action_adapter import PadCalibration
from panda_deployment.perception.nail_axis import NailAxis
from panda_deployment.perception.transforms import validate_transform

CAMERA = "l515_color_optical_frame"


def numbers(value, shape):
    a = np.asarray(value)
    if a.shape != shape or a.dtype.kind not in "iuf" or not np.isfinite(a).all():
        raise ValueError(f"Expected finite measured numbers of shape {shape}")
    return a.astype(float)


def pairs(rows, minimum):
    if not isinstance(rows, list) or len(rows) < minimum:
        raise ValueError(f"Need at least {minimum} paired XYZ measurements")
    points = numbers(rows, (len(rows), 2, 3))
    if (points[:, 0, 2] <= 0).any():
        raise ValueError("Color optical points must have positive depth")
    return points[:, 0], points[:, 1]


def errors(matrix, xyz, base):
    distances = 1000 * np.linalg.norm(xyz @ matrix[:3,:3].T + matrix[:3,3] - base, axis=1)
    return dict(count=len(distances), rms_mm=float(np.sqrt(np.mean(distances**2))),
                max_mm=float(distances.max()), per_point_mm=distances.tolist())


def camera_fit(data, current=None):
    if not isinstance(data["reference"], str) or not data["reference"].strip():
        raise ValueError("Provide the measurement reference")
    check, reference = pairs(data["check"], 1)
    report = dict(reference=data["reference"])
    if current is not None:
        if current["camera_frame"] != CAMERA:
            raise ValueError("Existing calibration has a different optical frame")
        existing = validate_transform(numbers(current["T_base_camera"], (4,4)))
        report["existing_validation"] = errors(existing, check, reference)
    if "fit" not in data:
        if current is None:
            raise ValueError("Provide --compare to validate without fitting")
        return None, report
    xyz, base = pairs(data["fit"], 3)
    x, y = xyz - xyz.mean(0), base - base.mean(0)
    u, singular, vt = np.linalg.svd(x.T @ y)
    if singular[1] <= max(1e-14, singular[0] * 1e-8):
        raise ValueError("Use non-collinear calibration points")
    matrix = np.eye(4)
    rotation = vt.T @ np.diag([1., 1., np.linalg.det(vt.T @ u.T)]) @ u.T
    matrix[:3,:3] = rotation
    matrix[:3,3] = base.mean(0) - rotation @ xyz.mean(0)
    validate_transform(matrix)
    if any(np.any(np.linalg.norm(xyz - row, axis=1) < 1e-9) for row in check):
        raise ValueError("Check points must be independent of fit points")
    report.update(fit=errors(matrix, xyz, base), validation=errors(matrix, check, reference))
    return dict(status="uncalibrated", camera_frame=CAMERA, reference=data["reference"],
                T_base_camera=matrix.tolist()), report


def nail_fit(data):
    front = numbers(data["unloaded_face_m"], (3,))
    inserted = numbers(data["inserted_face_m"], (3,))
    travel = float(numbers(data["insertion_m"], ()))
    half = float(numbers(data["half_thickness_m"], ()))
    if not 0 < travel <= .05 or not np.isclose(half, .005) or min(front[2], inserted[2]) <= 0:
        raise ValueError("Nail tracker requires a visible 10 mm disk and 0–50 mm travel")
    delta = front - inserted
    distance = np.linalg.norm(delta)
    if distance < 1e-8:
        raise ValueError("Measure two distinct disk positions")
    x = delta / distance
    y = np.cross(numbers(data["fixture_up"], (3,)), x)
    if np.linalg.norm(y) < 1e-8:
        raise ValueError("Fixture up cannot be parallel to the nail axis")
    y /= np.linalg.norm(y)
    matrix = np.eye(4)
    matrix[:3,:3] = np.column_stack((x, y, np.cross(x, y)))
    matrix[:3,3] = front - half * x
    NailAxis(CAMERA, matrix)
    return dict(status="uncalibrated", camera_frame=CAMERA, T_camera_disk_zero=matrix.tolist()), dict(
        measured_travel_mm=float(distance*1000), travel_error_mm=float((distance-travel)*1000))


def pad_fit(rows):
    if not isinstance(rows, list):
        raise ValueError("Expected pad measurement rows")
    table, residuals = [], []
    for row in rows:
        pose = validate_transform(numbers(row["T_base_ee"], (4,4)))
        left = numbers(row["left_base_m"], (3,))
        right = numbers(row["right_base_m"], (3,))
        width = float(numbers(row["width_m"], ()))
        offset = pose[:3,:3].T @ ((left + right) / 2 - pose[:3,3])
        table.append([width, *offset.tolist()])
        residuals.append(float(1000 * (np.linalg.norm(left - right) - width)))
    pads = PadCalibration(table)
    pads.offset(0.)
    pads.offset(.080)
    return dict(pad_offsets_by_width_m=table), dict(
        pad_calibration_id=pads.calibration_id, separation_minus_feedback_mm=residuals)


def generate(data, output, current=None):
    if not isinstance(data, dict) or not data or not set(data) <= {"l515", "nail", "pads"}:
        raise ValueError("Provide l515, nail or pads measurements")
    files, report = {}, {}
    if "l515" in data:
        candidate, report["l515"] = camera_fit(data["l515"], current)
        if candidate is not None:
            files["calibration.yaml"] = candidate
    if "nail" in data:
        files["nail_axis.yaml"], report["nail"] = nail_fit(data["nail"])
    if "pads" in data:
        files["pads.yaml"], report["pads"] = pad_fit(data["pads"])
    output.mkdir(mode=0o700, parents=True, exist_ok=False)
    for name, value in files.items():
        (output / name).write_text(yaml.safe_dump(value, sort_keys=False))
    (output / "residuals.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("measurements", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--compare", type=Path)
    args = parser.parse_args()
    try:
        current = yaml.safe_load(args.compare.read_text()) if args.compare else None
        report = generate(yaml.safe_load(args.measurements.read_text()), args.output, current)
        print(json.dumps(report, indent=2, allow_nan=False))
    except (OSError, KeyError, ValueError, TypeError, yaml.YAMLError, np.linalg.LinAlgError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
