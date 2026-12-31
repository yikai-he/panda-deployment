from collections import Counter
from types import SimpleNamespace

import numpy as np
import pytest

from maintenance.window_open_place import PLAN, guide, read_plan, render
from panda_deployment.tasks.window import placement
from panda_deployment import experiment_log as log


def test_window_open_plan(tmp_path):
    plan = read_plan(PLAN)
    assert list(plan) == list(range(1, 21))
    assert plan[1] == (525, 91)
    assert sorted(Counter(plan.values()).values()) == [4] * 5
    for x, y in plan.values():
        start = np.array([x, y, 180]) / 1000
        report = placement("window_open", start, start + [.130, 0, 0], -.040)
        assert not report["issues"]
    log.write_json(tmp_path / "setup.json", dict(task="window_open", placement=report))
    log.write_json(tmp_path / "episode.json", dict(task="window_open", task_success=True, evaluation_complete=True))
    log.print_summary(tmp_path)
    assert report["message"] in (tmp_path / "summary.txt").read_text()


def test_closed_marker_top_and_open_direction():
    T = np.diag([1., -1., -1., 1.])
    T[:3, 3] = [-.525, .091, 1.245]
    K = np.array([[1000., 0, 320], [0, 1000., 240], [0, 0, 1]])
    pts = guide(K, T, (525, 91), 0)
    np.testing.assert_allclose(pts[4:], [[320, 240], [450, 240]])
    np.testing.assert_allclose(np.ptp(pts[:4], axis=0), [20.2, 18.2], atol=.0001)
    frame = SimpleNamespace(rgb=np.zeros((480, 640, 3), dtype=np.uint8), K=K)
    for i, xy in read_plan(PLAN).items():
        assert render(frame, T, i, xy, 0).any()
    assert not frame.rgb.any()
    with pytest.raises(ValueError):
        render(frame, T, 1, (800, 91), 0)
