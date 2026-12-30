"""Local proper rotations for unmarked boxes with nominal CAD dimensions."""
from itertools import permutations, product

import numpy as np


def box_rotations(size):
    """Only equally long local axes can be permuted. Reflections are excluded."""
    edges = np.asarray(size, dtype=float)
    if edges.shape != (3,) or not np.isfinite(edges).all() or np.any(edges <= 0):
        raise ValueError("Expected three finite positive box dimensions")
    axes = np.eye(3)
    signed_permutations = (
        axes[:, permutation] * signs
        for permutation in permutations(range(3))
        if np.array_equal(edges[list(permutation)], edges)
        for signs in product((-1, 1), repeat=3)
    )
    return np.stack([r for r in signed_permutations if np.linalg.det(r) > 0])


# Nominal local X, Y, Z in mm. Never infer equal edges from noisy measurements.
BOX_ROTATIONS = {
    "cube": box_rotations((40, 40, 40)),
    "cuboid": box_rotations((40, 80, 40)),
    "button_cap": box_rotations((65, 65, 20)),
}
# Yaw stabilization allows only rotations that preserve local +Z.
YAW_ORDER = {key: int(np.count_nonzero(group[:, 2, 2] == 1))
             for key, group in BOX_ROTATIONS.items()}


def nearest_yaw(rotation, previous, order):
    """Choose equivalent upright box yaw nearest to the last decision."""
    options = []
    for i in range(order):
        a = i * 2 * np.pi / order
        c, s = np.cos(a), np.sin(a)
        options.append(rotation @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]))
    return max(options, key=lambda r: np.trace(previous.T @ r))


def upright_rotation(rotation, reference, symmetries):
    """Select a face up, then the closest heading in the same parent frame.

    Both rotations are expressed in Base or both in Policy World (same +Z).
    Keep measured tilt. Right multiplication changes only the object's local axes.
    """
    candidates = rotation @ symmetries
    up = candidates[:, 2, 2]
    upright = candidates[up >= up.max() - 1e-12]
    # Maximizing trace(reference.T @ R) minimizes angular distance.
    scores = np.einsum("ij,nij->n", reference, upright)
    nearest = upright[scores >= scores.max() - 1e-12]
    # At exact ties, choose by physical orientation, independent of tracker labels.
    return max(nearest, key=lambda r: tuple(r.ravel())).copy()
