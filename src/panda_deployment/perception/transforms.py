"""Pure SE(3) utilities; transforms map child coordinates into parent coordinates."""

from __future__ import annotations
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    import numpy.typing as npt


def validate_transform(T: npt.ArrayLike, *, atol: float = 1e-5) -> np.ndarray:
    out = np.asarray(T)
    if out.shape != (4, 4) or out.dtype.kind != "f" or not np.all(np.isfinite(out)):
        raise ValueError("transform must be a finite floating-point 4x4 matrix")
    if not np.allclose(out[3], [0, 0, 0, 1], atol=atol):
        raise ValueError("transform bottom row must be [0, 0, 0, 1]")
    R = out[:3, :3]
    if not np.allclose(R.T @ R, np.eye(3), atol=atol) or not np.isclose(
        np.linalg.det(R), 1, atol=atol
    ):
        raise ValueError("rotation must be orthonormal with determinant +1")
    return out


def compose(
    T_parent_middle: npt.ArrayLike, T_middle_child: npt.ArrayLike
) -> np.ndarray:
    return validate_transform(
        validate_transform(T_parent_middle) @ validate_transform(T_middle_child)
    )


def invert(T_parent_child: npt.ArrayLike) -> np.ndarray:
    T = validate_transform(T_parent_child)
    result = np.eye(4, dtype=T.dtype)
    result[:3, :3] = T[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ T[:3, 3]
    return result


def transform_point(
    T_parent_child: npt.ArrayLike, point_child: npt.ArrayLike
) -> np.ndarray:
    T = validate_transform(T_parent_child)
    point = np.asarray(point_child)
    if point.shape != (3,) or not np.all(np.isfinite(point)):
        raise ValueError("point must be a finite 3-vector")
    return T[:3, :3] @ point + T[:3, 3]


def rotation_matrix_xyzw(quaternion: npt.ArrayLike) -> np.ndarray:
    q = np.asarray(quaternion, dtype=np.float64)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError("expected a unit XYZW quaternion")
    norm = np.linalg.norm(q)
    if not np.isclose(norm, 1, atol=1e-5, rtol=0):
        raise ValueError("expected a unit XYZW quaternion")
    x, y, z, w = q / norm
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def rotation_xyzw(R: npt.ArrayLike) -> np.ndarray:
    """Convert a validated rotation to XYZW using the dominant component sign.

    The branch order matches the Panda training path's JAX Rotation.from_matrix.
    """
    rotation = np.asarray(R, dtype=np.float64)
    if rotation.shape != (3, 3):
        raise ValueError("rotation must be 3x3")
    trace = float(rotation.trace())
    i = int(np.argmax((*rotation.diagonal(), trace)))
    q = np.empty(4, dtype=np.float64)
    if i == 3:
        q[:] = (rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0],
                rotation[1, 0] - rotation[0, 1], 1 + trace)
    else:
        j, k = (i + 1) % 3, (i + 2) % 3
        q[i] = 1 - trace + 2 * rotation[i, i]
        q[j] = rotation[j, i] + rotation[i, j]
        q[k] = rotation[k, i] + rotation[i, k]
        q[3] = rotation[k, j] - rotation[j, k]
    return q / np.linalg.norm(q)
