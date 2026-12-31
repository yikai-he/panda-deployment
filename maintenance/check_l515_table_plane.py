#!/usr/bin/env python3
"""Fit a tabletop in the robot base frame using one L515 depth snapshot."""

from __future__ import annotations

import argparse
import json
import logging
import os
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from panda_deployment.perception.realsense import create_camera
from panda_deployment.perception.transforms import validate_transform


def load_extrinsic(path: Path, translation_unit: str) -> np.ndarray:
    """Read one row-major rigid transform as numeric text."""
    separators = str.maketrans(",[]", "   ")
    with path.open(encoding="utf-8-sig") as source:
        rows = [row for line in source if (row := line.partition("#")[0].translate(separators).strip())]
    expected = "extrinsic TXT must contain one numeric 3x4 or 4x4 rigid transform in row-major order"
    if not rows:
        raise ValueError(expected)
    try:
        matrix = np.loadtxt(rows, ndmin=2)
    except ValueError as exc:
        raise ValueError(expected) from exc
    if matrix.size in (12, 16) and 1 in matrix.shape:
        matrix = matrix.reshape(-1, 4)
    if matrix.shape == (3, 4):
        matrix = np.vstack((matrix, [0, 0, 0, 1]))
    if matrix.shape != (4, 4):
        raise ValueError(expected)
    if translation_unit == "mm":
        matrix[:3, 3] *= 0.001
    return validate_transform(matrix, atol=1e-4)


def base_from_depth(matrix: np.ndarray, convention: str, color_from_depth: np.ndarray) -> np.ndarray:
    if convention.endswith("-from-base"):
        matrix = np.linalg.inv(matrix)
    if "color" in convention:
        matrix = matrix @ color_from_depth
    return matrix


def tabletop_mask(shape: tuple[int, int], regions: list[tuple[int, int, int, int]]) -> np.ndarray:
    height, width = shape
    mask = np.zeros(shape, dtype=bool)
    for x, y, w, h in regions:
        if x < 0 or y < 0 or w <= 0 or h <= 0 or x + w > width or y + h > height:
            raise ValueError(f"ROI {(x, y, w, h)} is outside the {width}x{height} raw depth image")
        mask[y:y + h, x:x + w] = True
    return mask


def select_regions(depth: np.ndarray, valid: np.ndarray) -> list[tuple[int, int, int, int]]:
    import cv2

    near, far = np.percentile(depth[valid], [2, 98])
    shade = np.zeros(depth.shape, dtype=np.uint8)
    shade[valid] = np.clip((depth[valid] - near) / max(far - near, 1e-6) * 255, 0, 255)
    preview = cv2.applyColorMap(shade, cv2.COLORMAP_TURBO)
    preview[~valid] = 0
    window = "Raw depth | select clear tabletop patches"
    print("Drag each table ROI, press Enter or Space to keep it, and Esc to finish.", file=sys.stderr)
    try:
        # Older HighGUI bindings always print their interactive instructions.
        options = {"printNotice": False} if "printNotice" in (cv2.selectROIs.__doc__ or "") else {}
        selected = cv2.selectROIs(window, preview, showCrosshair=True, fromCenter=False, **options)
    finally:
        cv2.destroyAllWindows()
    return [tuple(map(int, region)) for region in selected]


def fit_plane(points: np.ndarray, threshold_m: float) -> tuple[np.ndarray, float, np.ndarray]:
    if len(points) < 30:
        raise ValueError("select at least 30 valid depth points from the tabletop")
    rng = np.random.default_rng(0)
    sample = points[rng.choice(len(points), 8000, replace=False)] if len(points) > 8000 else points
    best_count = 0
    best_plane = None
    for _ in range(256):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length <= 1e-12:
            continue
        normal /= length
        offset = -float(normal @ a)
        distance = np.abs(np.einsum("ij,j->i", sample, normal) + offset)
        count = np.count_nonzero(distance <= threshold_m)
        if count > best_count:
            best_count = count
            best_plane = normal, offset
    if best_plane is None:
        raise ValueError("could not find a plane from the selected points")
    normal, offset = best_plane
    inliers = np.abs(np.einsum("ij,j->i", points, normal) + offset) <= threshold_m
    for _ in range(2):
        if np.count_nonzero(inliers) < 30:
            raise ValueError("the fitted plane has fewer than 30 inliers")
        center = points[inliers].mean(axis=0)
        _, spread, axes = np.linalg.svd(points[inliers] - center, full_matrices=False)
        if spread[1] <= 1e-6:
            raise ValueError("plane inliers are nearly collinear; select a wider tabletop patch")
        normal = axes[-1]
        if normal[2] < 0:
            normal = -normal
        offset = -float(normal @ center)
        inliers = np.abs(np.einsum("ij,j->i", points, normal) + offset) <= threshold_m
    if np.count_nonzero(inliers) < 30:
        raise ValueError("the refined plane has fewer than 30 inliers")
    return normal, offset, inliers


def plane_metrics(points: np.ndarray, normal: np.ndarray, offset: float, inliers: np.ndarray) -> dict:
    fitted = points[inliers]
    center_x, center_y = fitted.mean(axis=0)[:2]
    nx, ny, nz = normal
    residual = np.abs(fitted @ normal + offset) * 1000
    return {
        "normal_in_base": normal.tolist(),
        "offset_m": offset,
        "angle_to_base_xy_deg": float(np.degrees(np.arctan2(np.hypot(nx, ny), nz))),
        "height_at_base_xy_origin_mm": float(-1000 * offset / nz) if nz > 1e-6 else None,
        "height_at_inlier_centroid_xy_mm": float(-1000 * (offset + nx * center_x + ny * center_y) / nz)
        if nz > 1e-6 else None,
        "inlier_centroid_xy_mm": [float(1000 * center_x), float(1000 * center_y)],
        "valid_roi_points": len(points),
        "inlier_points": len(fitted),
        "inlier_fraction": len(fitted) / len(points),
        "inlier_residual_mm": {
            "mean_absolute": float(residual.mean()),
            "rms": float(np.sqrt(np.mean(residual**2))),
            "p95": float(np.percentile(residual, 95)),
            "max": float(residual.max()),
        },
    }


def show_cloud(plt, scene: np.ndarray, fitted: np.ndarray) -> None:
    fig = plt.figure("L515 tabletop in robot base frame")
    axes = fig.add_subplot(projection="3d")
    for points, limit, color, name in ((scene, 20000, "0.5", "Scene"), (fitted, 7000, "teal", "Plane inliers")):
        draw = points[::max(1, (len(points) + limit - 1) // limit)]
        axes.scatter(*draw.T, s=1, c=color, label=name)
    for axis, color in zip(np.eye(3) * 0.10, ("red", "green", "blue")):
        axes.quiver(0, 0, 0, *axis, color=color)
    axes.scatter(0, 0, 0, c="black", label="Base origin")
    axes.auto_scale_xyz([0, 0.10], [0, 0.10], [0, 0.10], had_data=True)
    axes.set(xlabel="Base X (m)", ylabel="Base Y (m)", zlabel="Base Z (m)")
    axes.set_box_aspect([max(0.1, high - low) for low, high in
                         (axes.get_xlim3d(), axes.get_ylim3d(), axes.get_zlim3d())])
    axes.legend()
    plt.show()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True, help="existing private L515 perception YAML")
    parser.add_argument("--serial", help="override live.camera.serial")
    parser.add_argument("--extrinsic", type=Path, required=True, help="historical extrinsic text file")
    parser.add_argument("--transform", required=True, choices=("base-from-depth", "depth-from-base",
                                                               "base-from-color", "color-from-base"),
                        help="verified target-from-source convention in the historical file")
    parser.add_argument("--translation-unit", choices=("m", "mm"), required=True, help="unit used in the file")
    parser.add_argument("--roi", nargs=4, type=int, action="append", metavar=("X", "Y", "W", "H"),
                        help="raw depth pixel ROI, repeat for separate clear patches")
    parser.add_argument("--threshold-mm", type=float, default=3.0, help="RANSAC inlier distance (default: 3 mm)")
    parser.add_argument("--no-show", action="store_true", help="skip the 3D window; use --roi for headless capture")
    args = parser.parse_args(argv)
    if not np.isfinite(args.threshold_mm) or args.threshold_mm <= 0:
        parser.error("--threshold-mm must be finite and positive")

    try:
        matrix = load_extrinsic(args.extrinsic, args.translation_unit)
        live = yaml.safe_load(args.config.read_text(encoding="utf-8"))["live"]
        options = dict(live["camera"])
        if options.get("camera_model") != "l515":
            raise ValueError("live.camera.camera_model must be l515")
        if args.serial is not None:
            options["serial"] = args.serial
        if sys.platform.startswith("linux") and not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
            if not args.roi or not args.no_show:
                raise ValueError("a desktop session is required for the windows; use --roi and --no-show for headless capture")
        if not args.no_show:
            import matplotlib.pyplot as plt

        camera = create_camera(options)
        try:
            camera.start()
            timeout_s = float(live.get("source", {}).get("no_frame_timeout_s", 10.0))
            capture = camera.read_raw_depth_cloud(timeout_s)
            if capture is None:
                raise TimeoutError("no valid L515 depth frame after warm-up")
        finally:
            camera.stop()

        raw_points, color_from_depth = capture
        transform = base_from_depth(matrix, args.transform, color_from_depth)
        valid = np.isfinite(raw_points).all(axis=2) & (raw_points[..., 2] > 0)
        if not valid.any():
            raise ValueError("the depth snapshot has no valid vertices")
        regions = args.roi or select_regions(raw_points[..., 2], valid)
        if not regions:
            raise ValueError("no tabletop ROI selected")
        roi = tabletop_mask(valid.shape, regions)[valid]
        scene = raw_points[valid] @ transform[:3, :3].T + transform[:3, 3]
        points = scene[roi]
        normal, offset, inliers = fit_plane(points, args.threshold_mm / 1000)
        report = {
            "source_frame": "l515_depth_optical_frame",
            "raw_depth_shape": list(valid.shape),
            "transform_in_file": args.transform,
            "translation_unit_in_file": args.translation_unit,
            "roi_xywh": [list(region) for region in regions],
            "valid_depth_points": len(scene),
            "ransac_threshold_mm": args.threshold_mm,
            "plane": plane_metrics(points, normal, offset, inliers),
        }
        print(json.dumps(report, indent=2), flush=True)
        if not args.no_show:
            show_cloud(plt, scene, points[inliers])
    except KeyboardInterrupt:
        return 130
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError, yaml.YAMLError) as exc:
        print(f"L515 tabletop check: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    raise SystemExit(main())
