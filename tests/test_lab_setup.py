import json

import numpy as np
import pytest
import yaml

from panda_deployment.lab_tasks import SITE_LIMIT_TASKS
from maintenance import lab_calibrate as fit
from scripts import lab_setup as site


def camera_data():
    matrix = np.array([[0., -1, 0, .3], [1., 0, 0, .1], [0., 0, 1, -.5], [0., 0, 0, 1]])
    points = [[0, 0, .7], [.1, 0, .7], [0, .2, .7], [.02, .06, .9]]
    pairs = [[p, (matrix @ [*p, 1])[:3].tolist()] for p in points]
    return dict(reference="fixture", fit=pairs[:3], check=pairs[3:]), matrix


def test_camera_candidate_and_validation_only(tmp_path):
    data, matrix = camera_data()
    existing = dict(camera_frame=fit.CAMERA, T_base_camera=matrix.tolist())
    existing["T_base_camera"][0][3] += .003
    out = tmp_path / "candidate"
    report = fit.generate(dict(l515=data), out, existing)["l515"]
    assert report["validation"]["max_mm"] < 1e-8
    assert report["existing_validation"]["rms_mm"] == pytest.approx(3.)
    candidate = site.read(out / "calibration.yaml")
    assert candidate["status"] == "uncalibrated"
    np.testing.assert_allclose(candidate["T_base_camera"], matrix, atol=1e-12)
    with pytest.raises(FileExistsError):
        fit.generate(dict(l515=data), out)
    del data["fit"]
    out = tmp_path / "review"
    fit.generate(dict(l515=data), out, existing)
    assert [p.name for p in out.iterdir()] == ["residuals.json"]
    with pytest.raises(ValueError, match="compare"):
        fit.camera_fit(data)
    with pytest.raises(ValueError, match="frame"):
        fit.camera_fit(data, dict(existing, camera_frame="depth"))


def test_invalid_fit():
    data, _ = camera_data()
    with pytest.raises(ValueError, match="independent"):
        fit.camera_fit(dict(data, check=data["fit"][:1]))
    data["fit"][2] = data["fit"][1]
    with pytest.raises(ValueError, match="collinear"):
        fit.camera_fit(data)
    data["fit"][0][0][2] = float("nan")
    with pytest.raises(ValueError, match="finite"):
        fit.camera_fit(data)


def test_hammer_candidates():
    nail = dict(unloaded_face_m=[0, 0, .8], inserted_face_m=[0, 0, .834],
                insertion_m=.034, fixture_up=[0, -1, 0], half_thickness_m=.005)
    candidate, residual = fit.nail_fit(nail)
    assert candidate["status"] == "uncalibrated"
    zero = np.array(candidate["T_camera_disk_zero"])
    np.testing.assert_allclose(zero[:3, 0], [0, 0, -1])
    np.testing.assert_allclose(zero[:3, 3], [0, 0, .805])
    assert abs(residual["travel_error_mm"]) < 1e-9
    with pytest.raises(ValueError, match="parallel"):
        fit.nail_fit(dict(nail, fixture_up=[0, 0, 1]))
    _, pose = camera_data()
    rows = [dict(width_m=w, T_base_ee=pose, left_base_m=[.31-w/2, .12, -.6],
                 right_base_m=[.31+w/2, .12, -.6]) for w in [0., .08]]
    pads, report = fit.pad_fit(rows)
    np.testing.assert_allclose(pads["pad_offsets_by_width_m"][1], [.08, .02, -.01, -.1])
    np.testing.assert_allclose(report["separation_minus_feedback_mm"], 0., atol=1e-10)
    rows[1]["width_m"] = .07
    with pytest.raises(ValueError):
        fit.pad_fit(rows)


def test_site_init_and_checks(tmp_path, monkeypatch):
    site.initialize(tmp_path, "1234", "/tmp/ros")
    old = tmp_path / "camera.yaml"
    assert site.read(old)["live"]["camera"]["serial"] == "1234"
    assert site.initialize(tmp_path, "other") == []
    assert site.read(old)["live"]["camera"]["serial"] == "1234"
    for task in SITE_LIMIT_TASKS:
        assert not (tmp_path / f"{task}.limits.json").exists()
        assert site.read(tmp_path / f"episodes/{task}.yaml")["task"] == task
    monkeypatch.setattr(site, "LOCAL", tmp_path)
    report = site.inspect(role="controller")
    assert report["reach.limits"] == "OK"
    assert all(report[t + ".limits"] == "OK" for t in SITE_LIMIT_TASKS)
    assert all(report[t + ".gripper"] == "OK" for t in site.DYNAMIC_TASKS)
    with pytest.raises(ValueError):
        site.check_calibration(tmp_path)
    data, _ = camera_data()
    camera, _ = fit.camera_fit(data)
    (tmp_path / "calibration.yaml").write_text(yaml.safe_dump(dict(camera, status="calibrated")))
    site.check_calibration(tmp_path)
    episode = tmp_path / "episodes/push_cube.yaml"
    episode.write_text(yaml.safe_dump(dict(site.read(episode), tcp_offset_ee_m=[0., 0., -.09])))
    (tmp_path / "lab.env").write_text("ROS_STATE_DIR=/tmp/ros\nROS_STATE_TOPIC=/panda_hardware/state\n")
    site.check_episode(tmp_path, "push_cube")
    episode.unlink()
    site.check_episode(tmp_path, "push_cube")
    site.check_episode(tmp_path, "reach")


def test_common_camera_and_ipc(tmp_path):
    sdk = tmp_path / "pyrealsense2"
    sdk.mkdir()
    (sdk / "__init__.py").write_text("raise AssertionError('must not import SDK')")
    site.initialize(tmp_path, "f1422689", "/tmp/ros_state", str(sdk))
    live = site.read(tmp_path / "camera.yaml")
    site.validate_camera(live["live"]["camera"])
    from panda_deployment.lab_site import ipc_directory
    env = tmp_path / "lab.env"
    template = (site.CONFIG / "lab.env.example").read_text()
    env.write_text(template.replace('LAB_ROOT=""', 'LAB_ROOT="/tmp"'))
    episode = tmp_path / "episodes/reach.yaml"
    assert ipc_directory({}, episode, tmp_path) == "/tmp/ros_state"
    assert ipc_directory(site.read(episode), episode, tmp_path) == "/tmp/ros_state"
    with pytest.raises(ValueError, match="ROS_STATE_DIR"):
        ipc_directory(dict(ipc_directory="/different"), episode, tmp_path)
    env.write_text('ROS_STATE_DIR="$(echo /tmp/ros)"')
    with pytest.raises(ValueError, match="simple assignment"):
        site.site_environment(tmp_path)


def test_skip_policy_is_explicit(tmp_path, monkeypatch):
    site.initialize(tmp_path)
    monkeypatch.setattr(site, "LOCAL", tmp_path)
    report = site.inspect(["push_cube"], "gpu", skip_policy=True)
    assert "push_cube.policy" not in report and "push_cube.limits" not in report
    assert report["camera"] != "OK"
    assert report["push_cube.episode"] != "OK"


@pytest.mark.parametrize("task", site.TASKS)
def test_templates_share_evaluation_defaults_only(tmp_path, task):
    from panda_deployment.lab_site import episode_settings
    site.initialize(tmp_path, with_examples=True)
    template = site.read(tmp_path / f"episodes/{task}.yaml")
    builtin = episode_settings(task, site.task_path(task))
    for key in ("task", "success_frames", "goal_world_m", "goal_mode", "window_handle_offset_z_m"):
        if key in template or task != "reach":
            assert template.get(key) == builtin.get(key)
    if task in site.DYNAMIC_TASKS:
        assert template["pad_offsets_by_width_m"][0] == [None] * 4
        assert None not in builtin["pad_offsets_by_width_m"][0]

def test_daily_init_skips_example_dependencies(tmp_path, monkeypatch):
    original = site.read
    def read_daily(path):
        assert not path.name.endswith("_limits.example.json")
        return original(path)
    with monkeypatch.context() as patch:
        patch.setattr(site, "read", read_daily)
        assert len(site.initialize(tmp_path)) == 5
    assert not (tmp_path / "episodes").exists()
    camera = tmp_path / "camera.yaml"
    camera.write_text("local edits")
    assert len(site.initialize(tmp_path, with_examples=True)) == len(site.TASKS)
    assert camera.read_text() == "local edits"
    assert site.initialize(tmp_path, with_examples=True) == []
