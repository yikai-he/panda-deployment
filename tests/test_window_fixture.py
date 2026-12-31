from dataclasses import replace
import hashlib
import json
from types import SimpleNamespace

import numpy as np
import pytest

from helpers.perception import CAL, frame, poses
from panda_deployment.lab_async import StateHistory
from panda_deployment.lab_episode import Decisions
from panda_deployment.lab_initialization import Initialization
from panda_deployment.lab_policy import LabPolicy
from panda_deployment.lab_tasks import ROOT, task_path
from panda_deployment.tasks.window import first_prediction, placement

TASK = "window_close"
KEY = "window_handle_marker"
CLOSED = np.array([.605, -.167, .180])
OPEN = CLOSED - np.array([.080, 0., 0.])


def test_real_marker():
    path = ROOT / "configs/lab_cad/window_handle_marker.obj"
    points = [line.split()[1:4] for line in path.read_text().splitlines() if line.startswith("v ")]
    np.testing.assert_allclose(np.ptp(np.array(points, float), axis=0), [.0202, .0182, .050])
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    assert digest == json.loads(path.with_name("manifest.json").read_text())["objects"][KEY]["sha256"]
    assert digest in (ROOT / "configs/lab_yolo_registry.json").read_text()


@pytest.mark.parametrize("shift", [[.10, 0, 0], [0, 0, .016], [0, -.10, 0]])
def test_bad_start_or_height(shift):
    assert placement(TASK, OPEN + shift, CLOSED + shift, -.040)["issues"]


def test_endpoint_guard():
    assert "workspace" in placement(TASK, OPEN + [.10,0,0], CLOSED + [.10,0,0], -.04)["message"]
    assert "80 mm" in placement(TASK, CLOSED, CLOSED + [.080,0,0], -.04)["message"]


@pytest.mark.parametrize("invalid,review", [(False, False), (False, True), (True, True), (True, False)])
def test_single_close_and_orientation_flip(tmp_path, invalid, review):
    site = tmp_path / "site"
    site.write_text(json.dumps(CAL))
    (tmp_path / "lab.env").write_text(f"ROS_STATE_DIR={tmp_path}/ipc\nROS_STATE_TOPIC=/panda_hardware/state\n")
    d = Decisions(TASK, task_path(TASK), site, None, task_stream=True)
    history = StateHistory(d.pads)
    history.status = "disarmed"
    setup = Initialization(d, tmp_path, setup_only=review)
    row = dict(tcp_base_m=[.435,-.038,.08875], width_m=.08, robot_state=dict(controller_status="disarmed"))

    def sample(n, handle):
        stamp = n * 125000000
        f = replace(frame(n), acquisition_monotonic_ns=stamp)
        pose = poses(TASK, n)
        matrix = pose[KEY].T_frame_object
        matrix[:3, 3] = handle + [-.1, 0., -.96]
        if n % 2:
            matrix[:3, :3] = np.diag([1., -1., -1.])
        packet = SimpleNamespace(frame=f, poses=pose)
        setup.sample(packet, row, (0, 1), history, stamp)
        return f, pose

    handle = OPEN + [.10 if invalid else .030, 0, 0]
    for n in range(1, 10):
        sample(n, handle)
    assert setup.phase == "initial"
    assert not (tmp_path / "setup.json").exists()
    if invalid and not review:
        with pytest.raises(ValueError, match="TCP workspace"):
            sample(10, handle)
        assert not json.loads((tmp_path / "setup.json").read_text())["setup_valid"]
        return
    f, pose = sample(10, handle)
    data = json.loads((tmp_path / "setup.json").read_text())
    assert data["setup_valid"] == (not invalid)
    assert not data["placement"]["in_training_range"]
    assert "WARNING" in data["placement"]["message"]
    assert not (tmp_path / "goal.png").exists()
    assert data["captured_goal"] is None
    assert "stroke_m" not in data["placement"]
    assert data["placement"]["closing_axis_base"] == [1, 0, 0]
    assert data["placement"]["target_travel_m"] == pytest.approx(.080)
    np.testing.assert_allclose(data["goal_base_m"], handle + [.080, 0, 0])
    model = LabPolicy(TASK, mock=True)
    report = first_prediction(data, model)
    assert not report["requests_sent"] and report["prediction"]["execution_disabled"]
    d.builder.goal = d.episode.goal
    actual = d.builder.observe(f, pose, row["tcp_base_m"], row["width_m"])
    np.testing.assert_allclose(report["observation"], actual, atol=1e-7)


@pytest.mark.parametrize("name", ["window_open", "window_close"])
def test_review_with_bundled_expert(tmp_path, monkeypatch, name):
    pytest.importorskip("torch")
    from scripts import window_review
    from panda_deployment.action_adapter import LAB_WORLD_FROM_BASE

    opening = name == "window_open"
    start = np.array([.525,.091,.18]) if opening else OPEN
    report = placement("window_open", start, start + [.130,0,0], -.04) if opening else placement(TASK, OPEN, CLOSED, -.04)
    def capture(task, **kwargs):
        assert task == name and kwargs["setup_only"] and not kwargs.get("task_stream")
        data = dict(task=name, initial={KEY: dict(position_base_m=start.tolist())},
                    goal_world_m=(np.array(LAB_WORLD_FROM_BASE) @ np.r_[report["target_base_m"],1])[:3].tolist(),
                    tcp_base_m=[.435,-.038,.08875], width_m=.08, setup_valid=True,
                    placement=report)
        (tmp_path / "setup.json").write_text(json.dumps(data))

    monkeypatch.setattr(window_review, "run_perception", capture)
    assert window_review.review(tmp_path, task=name) == 0
    report = json.loads((tmp_path / "review.json").read_text())
    assert report["prediction"]["source"] == "native_sac"
    assert len(report["observation"]) == 39
    assert len(report["prediction"]["masked_action"]) == 4
    assert np.isfinite(report["first_delta_along_open_mm" if opening else "first_delta_along_close_mm"])


@pytest.mark.parametrize("setup_only", [True, False])
def test_open_partial_target(tmp_path, setup_only):
    task = "window_open"
    site = tmp_path / "site"
    site.write_text(json.dumps(CAL))
    (tmp_path / "lab.env").write_text(f"ROS_STATE_DIR={tmp_path}/ipc\nROS_STATE_TOPIC=/panda_hardware/state\n")
    d = Decisions(task, task_path(task), site, None, task_stream=True)
    history = StateHistory(d.pads)
    history.status = "disarmed"
    setup = Initialization(d, tmp_path, setup_only=setup_only)
    row = dict(tcp_base_m=[.435,-.038,.08875], width_m=.08, robot_state=dict(controller_status="disarmed"))
    assert setup.phase == "initial"
    for n in range(1, 11):
        stamp = n * 125000000
        pose = poses(task, n)
        pose[KEY].T_frame_object[:3, 3] = [.425, .091, -.780]
        packet = SimpleNamespace(frame=replace(frame(n), acquisition_monotonic_ns=stamp), poses=pose)
        setup.sample(packet, row, (0, 1), history, stamp)
        if n < 10:
            assert setup.phase == "initial" and not (tmp_path / "setup.json").exists()
    data = json.loads((tmp_path / "setup.json").read_text())
    assert data["initial"][KEY]["samples"] == 10
    assert data["initial"][KEY]["span_s"] == pytest.approx(1.125)
    assert data["setup_valid"]
    assert setup.phase == "ready" and data["captured_goal"] is None
    assert "stroke_m" not in data["placement"]
    assert not (tmp_path / "open_reference.png").exists()
    np.testing.assert_allclose(data["goal_base_m"], [.655,.091,.18])
    np.testing.assert_allclose(data["placement"]["opening_axis_base"], [1.,0.,0.])
    np.testing.assert_allclose(data["placement"]["closed_marker_base_m"], [.525,.091,.22])
    preview = first_prediction(data, LabPolicy(task, mock=True))
    assert preview["first_delta_along_open_mm"] > 0
    assert not preview["requests_sent"]
    obs = np.array(preview["observation"], dtype=np.float32)
    np.testing.assert_array_equal(obs[7:11], np.zeros(4))
    obs[4:7] = d.episode.goal - .130 * d.episode.axis + .150 * d.builder.world_base[:3, 1]
    assert not d.episode.evaluate(obs)["geometry_reached"]
    for travel, reached in [(-.140, False), (.099, False), (.100, True), (.146, True), (.050, False)]:
        obs[4:7] = d.episode.goal + (travel - .130) * d.episode.axis
        assert d.episode.evaluate(obs)["geometry_reached"] == reached


@pytest.mark.parametrize("shift,valid", [([.027, -.014, 0], True), ([-.028, 0, 0], False), ([0, .015, 0], False)])
def test_close_initial_range(shift, valid):
    result = placement(TASK, OPEN + shift, CLOSED + shift, -.040)
    assert not result["issues"]
    assert result["in_training_range"] == valid


def test_close_threshold_tracks_current_position():
    from panda_deployment.lab_episode import Episode
    episode = Episode(TASK, dict(goal_world_m=[0., 0., 0.]), np.eye(4))
    obs = np.zeros(39, dtype=np.float32)
    for remaining, inside in [(.026, False), (.025, True), (.030, False)]:
        obs[5] = -remaining
        assert episode.evaluate(obs)["geometry_reached"] == inside

@pytest.mark.parametrize("start", [[.546,.091,.18], [.525,.102,.18]])
def test_open_warns_outside_training(start):
    report = placement("window_open", start, np.array(start) + [.13,0,0], -.04)
    assert not report["issues"] and not report["in_training_range"]
    assert "WARNING" in report["message"]


def test_open_rejects_bad_height():
    assert placement("window_open", [.525,.091,.196], [.655,.091,.196], -.04)["issues"]


def test_open_rejects_unbuffered_goal():
    report = placement("window_open", [.525,.091,.18], [.701,.091,.18], -.04)
    assert any("TCP workspace" in issue for issue in report["issues"])

@pytest.mark.parametrize("task,travel", [("window_open", .130), ("window_close", .080)])
def test_old_capture_uses_current_handle_and_base_x(task, travel):
    from panda_deployment.lab_episode import Episode
    episode = Episode(task, dict(goal_mode="capture", closed_marker_base_m=[0.,0.,0.],
                                          opening_axis_base=[0.,1.,0.]), np.eye(4))
    assert episode.mode == "auto"
    start = np.array([.1,.4,.18])
    episode.freeze_goal(start)
    episode.freeze_goal(start + .1)
    np.testing.assert_allclose(episode.goal, start + travel * episode.world_base[:3, 0])
