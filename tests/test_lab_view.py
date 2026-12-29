"""Headless checks for the optional, read-only view."""
from queue import Queue
from types import SimpleNamespace
import time

import numpy as np
import pytest

from helpers.perception import frame, poses, session, T
from panda_deployment.lab_tasks import TASKS
from panda_deployment.lab_view import GREEN, ORANGE, Viewer, cad_corners, render, start_view, _display
from panda_deployment.perception.transforms import transform_point
from scripts.lab_perception import run_perception


@pytest.mark.parametrize("task", TASKS)
def test_projection_and_untouched_rgb(tmp_path, task):
    d = session(tmp_path, task)
    b, ep = d.builder, d.episode
    rgb = np.zeros((480, 640, 3), np.uint8)
    K = np.array([[1000., 0, 320], [0, 1000., 240], [0, 0, 1]])
    goal = transform_point(b.world_camera, [0, 0, 1])
    if task == "hammer":
        ep.axis = np.array([0., 1., 0.])
    objects = {k: transform_point(b.world_camera, [.1, .05*i, 1]) for i,k in enumerate(b.targets)}
    tcp = transform_point(b.world_camera, [-.1, .1, 1])
    progress = dict(completed_intervals=15, geometry_reached=False, success_confirmed=False, episode_success=False)
    corners = cad_corners(b.targets)
    camera_poses = {k: T(.1) for k in b.targets}
    image = render(b, ep, rgb, K, objects, tcp, goal, "tracking", progress, [], "", camera_poses, corners=corners)
    assert np.any(np.all(image == ORANGE, axis=-1))
    np.testing.assert_array_equal(image[240,320], GREEN)
    if ep.radius:
        assert image[240,320+round(ep.radius * 1000),1] > 200
    assert not rgb.any()
    lost = render(b, ep, rgb, K, {}, None, goal, "lost", {}, [], "", {}, corners=corners)
    assert not np.any(np.all(lost == ORANGE, axis=-1))
    assert not lost[240,420].any() and not lost[340,220].any()


def test_no_display_or_wrong_mode(tmp_path, monkeypatch):
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
    monkeypatch.setattr("sys.platform", "linux")
    assert start_view(None) is None
    with pytest.raises(ValueError, match="visualize"):
        run_perception("reach", episode=tmp_path, output=tmp_path, replay=tmp_path, visualize=True)


def test_full_queue_drops_frame_and_closed_viewer_stops_sending(tmp_path):
    d = session(tmp_path, "hammer")
    viewer = Viewer.__new__(Viewer)
    viewer.decisions = d
    viewer.process = SimpleNamespace(is_alive=lambda: True)
    viewer.queue = Queue(maxsize=1)
    viewer.disabled = False
    viewer.start = time.monotonic()
    viewer.frames = viewer.actions = 0
    viewer.rates = ""
    packet = SimpleNamespace(frame=frame(), poses=poses("hammer"))
    row = dict(scheduler="tracking", observation=list(range(39)), policy={})
    viewer.send(packet, None, row, None, 1)
    viewer.send(packet, None, row, None, 2)
    _, _, objects, tcp, *_, camera_poses = viewer.queue.get_nowait()
    np.testing.assert_array_equal(camera_poses["nail_disk"], T(1))
    np.testing.assert_array_equal(objects["nail_disk"], [11,12,13])
    np.testing.assert_array_equal(tcp, [0,1,2])
    viewer.process.is_alive = lambda: False
    viewer.send(packet, None, row, None, 3)
    assert viewer.disabled and viewer.queue.empty()


def test_display_hotkeys_and_cad_coordinates(tmp_path, monkeypatch):
    import cv2
    d = session(tmp_path, "push_cube")
    b = d.builder
    rgb = np.zeros((480, 640, 3), np.uint8)
    K = np.array([[1000., 0, 320], [0, 1000., 240], [0, 0, 1]])
    goal = transform_point(b.world_camera, [0, 0, 1])
    objects = {"cube": transform_point(b.world_camera, [.12, 0, 1])}
    item = (rgb, K, objects, None, goal, "tracking", {}, [], "Vision 20 Hz", {"cube": T(.1)})
    queue = Queue()
    keys = iter(map(ord, "dBGDffQ"))
    for _ in range(5):
        queue.put(item)
    frames, labels = [], []
    monkeypatch.setattr(cv2, "putText", lambda _, text, *args: labels.append(text))
    sizes, fullscreen = [], []
    monkeypatch.setattr(cv2, "setWindowProperty", lambda _, prop, mode: fullscreen.append(mode))
    monkeypatch.setattr(cv2, "resizeWindow", lambda _, w, h: sizes.append((w, h)))
    monkeypatch.setattr(cv2, "namedWindow", lambda *_: None)
    monkeypatch.setattr(cv2, "imshow", lambda _, image: frames.append(image))
    monkeypatch.setattr(cv2, "getWindowProperty", lambda *_: 1)
    monkeypatch.setattr(cv2, "waitKey", lambda _: next(keys))
    monkeypatch.setattr(cv2, "destroyAllWindows", lambda: None)
    _display(queue, b, d.episode)
    assert sizes == [(1280, 720)]
    assert fullscreen == [cv2.WINDOW_FULLSCREEN, cv2.WINDOW_NORMAL]
    plain, debug, axes, no_goal, hidden = frames
    assert "Goal Base (mm)   100.0   0.0   2000.0" in labels
    # The box is anchored at the CAD pose, even with a shifted task reference.
    np.testing.assert_array_equal(plain[240, 398], ORANGE)
    assert not plain[240, 420].any() and not plain[240, 370].any()
    assert debug[240, 420].any() and debug[240, 370].any()
    assert not np.any(np.all(axes == ORANGE, axis=-1))
    np.testing.assert_array_equal(axes[240, 320], GREEN)
    assert not no_goal[240, 320].any() and no_goal[240, 420].any()
    assert not hidden[150:].any() and not rgb.any()


@pytest.mark.parametrize("mode", ["raw", "overlay", "both"])
def test_video_playback(tmp_path, monkeypatch, mode):
    import cv2
    d = session(tmp_path, "reach")
    rgb = np.zeros((360, 640, 3), np.uint8)
    queue = Queue()
    for phase, red in (("setup_ready", 0), ("tracking", 100), ("tracking", 200)):
        rgb[:, :, 0] = red
        queue.put((rgb.copy(), np.eye(3), {}, None, None, phase, {}, [], "", {}))
    queue.put(None)
    for name in ("namedWindow", "resizeWindow", "imshow", "getWindowProperty", "waitKey", "destroyAllWindows"):
        monkeypatch.setattr(cv2, name, lambda *_: 1)
    monkeypatch.setenv("DISPLAY", ":0")
    monkeypatch.setenv("PANDA_VIDEO", mode)
    monkeypatch.setattr("panda_deployment.lab_view.Viewer",
                        lambda d, videos: _display(queue, d.builder, d.episode, videos))
    start_view(d, tmp_path)
    names = {"raw", "overlay"} if mode == "both" else {mode}
    assert {p.stem for p in tmp_path.glob("*.mp4")} == names
    for name in names:
        cap = cv2.VideoCapture(str(tmp_path / (name + ".mp4")))
        try:
            assert cap.get(cv2.CAP_PROP_FRAME_COUNT) == 2
            assert cap.get(cv2.CAP_PROP_FPS) == 8
            for red in (100, 200):
                ok, image = cap.read()
                assert ok and image.shape == rgb.shape
                assert abs(int(image[200, 320, 2]) - red) < 15
                assert (image[:40, :, 1].max() > 100) == (name == "overlay")
        finally:
            cap.release()
