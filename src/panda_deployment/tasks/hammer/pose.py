"""Resolve the hammer's head/handle ambiguity at RGB-D registration."""
from functools import lru_cache

import numpy as np

from ...lab_tasks import ROOT
from ...perception.visualization import project_object_points

# Visual consistency checks, independent of robot motion limits.
MIN_OVERLAP = .45
MIN_SHAPE_IOU = .60
MIN_SHAPE_GAP = .05
MAX_INITIAL_ANGLE_DEG = 15.


@lru_cache(maxsize=1)
def parts():
    # The exported OBJ labels each convex solid with a comment.
    groups = {}
    for line in (ROOT / "configs/lab_cad/hammer_body.obj").read_text().splitlines():
        if line.startswith("# "):
            name = line[2:]
        elif line.startswith("v "):
            groups.setdefault(name, []).append(line.split()[1:4])
    return {name: np.asarray(points, float) for name, points in groups.items()}


def contours(pose, K):
    import cv2
    for points in parts().values():
        uv = project_object_points(points, pose, K)
        if uv is None:
            return
        yield cv2.convexHull(np.rint(uv).astype(np.int32))


def silhouette(pose, K, shape):
    import cv2
    image = np.zeros(shape, np.uint8)
    for polygon in contours(pose, K):
        cv2.fillConvexPoly(image, polygon, 1)
    return image


def _normalized(mask):
    import cv2
    x, y, w, h = cv2.boundingRect(mask)
    if not w or not h:
        raise ValueError("Empty hammer silhouette")
    return cv2.resize(mask[y:y+h, x:x+w], (128, 128), interpolation=cv2.INTER_NEAREST)


def _iou(a, b):
    return np.count_nonzero(a & b) / np.count_nonzero(a | b)


def resolve_registration(pose, centered, K, mask):
    """Compare local Z half-turns about FoundationPose's centered mesh origin."""
    vertices = np.concatenate(list(parts().values()))
    center = (vertices.min(0) + vertices.max(0)) / 2
    if (not np.allclose(centered[:3, :3], pose[:3, :3], atol=1e-5)
            or not np.allclose(centered[:3, 3], pose[:3, 3] + pose[:3, :3] @ center, atol=1e-5)):
        raise ValueError("Unexpected FoundationPose hammer mesh center")
    flipped = pose.copy()
    flipped[:3, :2] *= -1
    flipped[:3, 3] = centered[:3, 3] - flipped[:3, :3] @ center
    observed = np.asarray(mask, np.uint8)
    shape = _normalized(observed)
    projections = [silhouette(p, K, observed.shape) for p in (pose, flipped)]
    scores = [_iou(shape, _normalized(m)) for m in projections]
    best = int(scores[1] > scores[0])
    overlap = _iou(observed, projections[best])
    if (overlap < MIN_OVERLAP or scores[best] < MIN_SHAPE_IOU
            or abs(scores[1] - scores[0]) < MIN_SHAPE_GAP):
        raise ValueError(f"Uncertain hammer head: shape IoU {scores[0]:.3f}/{scores[1]:.3f}, overlap {overlap:.3f}")
    return (flipped if best else pose), bool(best)


def initial_angle(rotation):
    # Training starts flat, head along Base +Y and striking face along -X.
    return float(np.degrees(np.arccos(np.clip((np.trace(rotation) - 1) / 2, -1., 1.))))


def draw_hammer(image, pose, K):
    """Draw the projected CAD outline and label the asymmetric ends on BGR."""
    import cv2
    outline = silhouette(pose, K, image.shape[:2])
    edges, _ = cv2.findContours(outline, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(image, edges, -1, (255, 215, 0), 2)
    grip = project_object_points(parts()["red"], pose, K)
    if grip is not None:
        band = cv2.convexHull(np.rint(grip).astype(np.int32))
        cv2.polylines(image, [band], True, (0, 220, 255), 2)
    for key, label in (("head", "HEAD"), ("end", "HANDLE")):
        uv = project_object_points([parts()[key].mean(0)], pose, K)
        if uv is not None:
            xy = tuple(np.rint(uv[0]).astype(int))
            cv2.circle(image, xy, 4, (255, 215, 0), -1)
            cv2.putText(image, label, (xy[0]-20, xy[1]-10), cv2.FONT_HERSHEY_SIMPLEX,
                        .5, (255, 215, 0), 2, cv2.LINE_AA)


def initial_orientation(rotation):
    angle = initial_angle(rotation)
    if not angle <= MAX_INITIAL_ANGLE_DEG:
        raise ValueError(f"Hammer orientation error {angle:.1f} deg exceeds {MAX_INITIAL_ANGLE_DEG:g} deg. "
                         "Check HEAD along Base +Y and striking face along -X in setup.png.")
    return dict(initial_angle_deg=angle, head_axis_base=rotation[:, 1].tolist(),
                striking_axis_base=(-rotation[:, 0]).tolist())
