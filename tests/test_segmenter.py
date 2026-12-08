import sys
from types import SimpleNamespace

import numpy as np
import pytest

from panda_deployment.perception.interfaces import RGBDFrame
from panda_deployment.perception.segmenter import YoloSegmenter


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_yolo_forwards_selected_device(tmp_path, monkeypatch, device):
    class MockYolo:
        def __init__(self, _weights):
            pass

        def predict(self, *, device, **_kwargs):
            devices.append(device)
            return []

    devices = []
    monkeypatch.setitem(sys.modules, "ultralytics", SimpleNamespace(YOLO=MockYolo))
    weights = tmp_path / "synthetic.pt"
    weights.touch()
    segmenter = YoloSegmenter(weights, device=device)
    frame = RGBDFrame(
        np.zeros((2, 2, 3), np.uint8), np.ones((2, 2), np.float32),
        np.eye(3, dtype=np.float32), 0, None, "optical_frame",
    )
    assert segmenter.detect(frame) is None
    assert devices == [device]
