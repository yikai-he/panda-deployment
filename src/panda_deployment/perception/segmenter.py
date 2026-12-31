"""Shared mask geometry and RGB-D validation."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Protocol

import numpy as np

from .interfaces import RGBDFrame


@dataclass(frozen=True)
class Segmentation:
    mask: np.ndarray
    confidence: float
    metadata: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.mask.dtype != np.bool_ or self.mask.ndim != 2:
            raise ValueError("segmentation mask must be a 2D boolean array")
        if not 0 <= self.confidence <= 1:
            raise ValueError("segmentation confidence must be in [0, 1]")


class Segmenter(Protocol):
    def detect(self, frame: RGBDFrame) -> Segmentation | None: ...


@dataclass(frozen=True)
class MaskValidationConfig:
    """Image and metric-depth checks applied to selected registration masks."""

    min_pixels: int = 50
    max_pixels: int = 100_000
    min_valid_depth_fraction: float = 0.50
    min_median_depth_m: float = 0.05
    max_median_depth_m: float = 3.0
    min_fill_ratio: float = 0.30
    max_aspect_ratio: float = 3.0


def keep_largest_component(mask: np.ndarray) -> np.ndarray:
    """Return the largest 8-connected component as a boolean mask."""
    if mask.ndim != 2:
        raise ValueError("mask must be 2D")
    cv2 = __import__("cv2")
    binary = (mask > 0).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(binary, connectivity=8)
    if count <= 1:
        return binary.astype(bool)
    label = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    return labels == label


def analyze_mask_geometry(mask: np.ndarray) -> dict[str, Any] | None:
    binary = mask > 0
    ys, xs = np.nonzero(binary)
    area = int(xs.size)
    if area == 0:
        return None
    left, right, top, bottom = (
        int(xs.min()),
        int(xs.max()),
        int(ys.min()),
        int(ys.max()),
    )
    width, height = right - left + 1, bottom - top + 1
    return {
        "area": area,
        "pixels": float(area),
        "bbox": (left, top, width, height),
        "center": (float(xs.mean()), float(ys.mean())),
        "fill_ratio": float(area / (width * height)),
        "aspect_ratio": float(max(width / height, height / width)),
    }


def mask_rgbd_centroid(frame: RGBDFrame, mask: np.ndarray) -> np.ndarray | None:
    valid = (mask > 0) & (frame.depth_m > 0)
    ys, xs = np.nonzero(valid)
    if xs.size == 0:
        return None
    z = frame.depth_m[ys, xs].astype(np.float32)
    x = (xs.astype(np.float32) - frame.K[0, 2]) * z / frame.K[0, 0]
    y = (ys.astype(np.float32) - frame.K[1, 2]) * z / frame.K[1, 1]
    return np.array([np.median(x), np.median(y), np.median(z)], dtype=np.float32)


def validate_mask(
    frame: RGBDFrame, mask: np.ndarray, config: MaskValidationConfig
) -> tuple[bool, str | None]:
    if mask.shape != frame.depth_m.shape:
        return False, "mask/image shape mismatch"
    geometry = analyze_mask_geometry(mask)
    if (
        geometry is None
        or not config.min_pixels <= geometry["area"] <= config.max_pixels
    ):
        return False, "mask pixel count outside configured range"
    if (
        geometry["fill_ratio"] < config.min_fill_ratio
        or geometry["aspect_ratio"] > config.max_aspect_ratio
    ):
        return False, "mask geometry outside configured range"
    depths = frame.depth_m[mask > 0]
    valid = depths > 0
    if depths.size == 0 or valid.mean() < config.min_valid_depth_fraction:
        return False, "insufficient valid depth in mask"
    median = float(np.median(depths[valid]))
    if not config.min_median_depth_m <= median <= config.max_median_depth_m:
        return False, "masked depth outside configured range"
    return True, None
