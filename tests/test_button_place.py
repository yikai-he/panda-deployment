from collections import Counter
from types import SimpleNamespace

import numpy as np
import pytest

from scripts.button_place import cap_outline, render, targets
from panda_deployment.lab_initialization import button_placement


def test_button_plan():
    plan = targets()
    assert list(plan) == list(range(1, 21))
    assert plan[1] == (610, -38)
    assert sorted(Counter(plan.values()).values()) == [4] * 5
    for x, y in plan.values():
        cap = np.array([x, y, 220]) / 1000
        result = button_placement(dict(position_base_m=cap, rotation_base=np.eye(3)), cap - [0, 0, .015])
        assert result["in_training_range"] and result["goal_in_target_workspace"]


def test_button_projection():
    # Synthetic overhead camera, 1 pixel/mm at the released top plane.
    T = np.diag([1., -1., -1., 1.])
    T[:3, 3] = [-.61, -.038, 1.23]
    K = np.array([[1000., 0, 320], [0, 1000., 240], [0, 0, 1]])
    pts = cap_outline(K, T, (610, -38), 0)
    np.testing.assert_allclose(pts.mean(axis=0), [320, 240])
    np.testing.assert_allclose(np.ptp(pts, axis=0), [65, 65])
    frame = SimpleNamespace(rgb=np.zeros((480, 640, 3), dtype=np.uint8), K=K)
    for i, xy in targets().items():
        assert render(frame, T, i, xy, 0).any()
    assert not frame.rgb.any()
    with pytest.raises(ValueError):
        render(frame, T, 1, (1500, 0), 0)
