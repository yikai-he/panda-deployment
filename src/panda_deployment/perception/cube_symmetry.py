"""Proper rotational symmetries of unmarked cubes and square-section cuboids."""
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


# The 40 x 80 x 40 mm cuboid has a unique long axis (local Y).
CUBOID_ROTATIONS = CUBE_ROTATIONS[np.abs(CUBE_ROTATIONS[:, 1, 1]) == 1]


# The 65 x 65 x 20 mm button cap has a unique thin axis (local Z).
BUTTON_ROTATIONS = CUBE_ROTATIONS[np.abs(CUBE_ROTATIONS[:, 2, 2]) == 1]


def upright_button_rotation(rotation, reference):
    return _upright_rotation(rotation, reference, BUTTON_ROTATIONS)


def upright_reach_rotation(rotation, reference):
    return _upright_rotation(rotation, reference, CUBE_ROTATIONS)


def upright_cuboid_rotation(rotation, reference):
    return _upright_rotation(rotation, reference, CUBOID_ROTATIONS)


def _upright_rotation(rotation, reference, symmetries):
    """Select a face up, then the closest heading in the same parent frame.

    Both rotations are expressed in Base or both in Policy World (same +Z).
    Keep measured tilt. Right multiplication changes only the cube's local axes.
    """
    candidates = rotation @ symmetries
    up = candidates[:, 2, 2]
    upright = candidates[up >= up.max() - 1e-12]
    # Maximizing trace(reference.T @ R) minimizes angular distance.
    scores = np.einsum("ij,nij->n", reference, upright)
    nearest = upright[scores >= scores.max() - 1e-12]
    # At exact ties, choose by physical orientation, independent of tracker labels.
    return max(nearest, key=lambda r: tuple(r.ravel())).copy()
