"""Proper rotational symmetries of an unmarked cube."""
from itertools import permutations, product

import numpy as np


def _cube_rotations() -> np.ndarray:
    axes = np.eye(3)
    signed_permutations = (
        axes[:, permutation] * signs
        for permutation in permutations(range(3))
        for signs in product((-1, 1), repeat=3)
    )
    return np.stack([rotation for rotation in signed_permutations if np.linalg.det(rotation) > 0])


CUBE_ROTATIONS = _cube_rotations()


def upright_reach_rotation(rotation, reference):
    """Select a face up, then the closest heading in the same parent frame.

    Both rotations are expressed in Base or both in Policy World (same +Z).
    Keep measured tilt. Right multiplication changes only the cube's local axes.
    """
    candidates = rotation @ CUBE_ROTATIONS
    up = candidates[:, 2, 2]
    upright = candidates[up >= up.max() - 1e-12]
    # Maximizing trace(reference.T @ R) minimizes angular distance.
    scores = np.einsum("ij,nij->n", reference, upright)
    nearest = upright[scores >= scores.max() - 1e-12]
    # At exact ties, choose by physical orientation, independent of tracker labels.
    return max(nearest, key=lambda r: tuple(r.ravel())).copy()
