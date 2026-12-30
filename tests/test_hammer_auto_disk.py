"""Synthetic aligned RGB-D with an oblique view of the unloaded green disk."""
from dataclasses import replace
import json
from types import SimpleNamespace

import numpy as np
import pytest

from helpers.perception import frame, poses
from panda_deployment.lab_async import DecisionClock, StateHistory
from panda_deployment.lab_episode import Decisions
from panda_deployment.lab_initialization import Initialization
from panda_deployment.lab_tasks import task_path
from panda_deployment.perception.nail_axis import NailTracker

XFORM = np.array([[.055615277,.406497801,-.911957518,1.098295542],
                  [.998324381,-.008019807,.057307552,-.062387695],
                  [.015981677,-.913616570,-.406262685,.390209010],[0.,0.,0.,1.]])
CENTER = np.array([.350,.125,.110])


def synthetic(center=CENTER, tilt=0., radius=.040):
    K = np.array([[900.,0.,100.],[0.,900.,100.],[0.,0.,1.]])
    origin = XFORM[:3,3]
    face = center + [.005,0.,0.]
    p = XFORM[:3,:3].T @ (face-origin)
    K[:2,2] -= 900*p[:2]/p[2]
    v,u = np.indices((200,200))
    rays = np.stack((u,v,np.ones_like(v)),axis=-1) @ np.linalg.inv(K).T @ XFORM[:3,:3].T
    normal = np.array([1.,tilt,0.])
    depth = ((face-origin) @ normal) / (rays @ normal)
    mask = np.linalg.norm(origin + rays*depth[:,:,None] - face,axis=2) < radius
    return replace(frame(), rgb=np.zeros((200,200,3),np.uint8), K=K,
                   depth_m=np.where(mask,depth,0.).astype(np.float32)), mask


@pytest.fixture
def decisions(tmp_path):
    site = tmp_path / "site"
    site.write_text(json.dumps(dict(status="calibrated",reference="synthetic",
                                   camera_frame="camera", T_base_camera=XFORM.tolist())))
    (tmp_path/"lab.env").write_text(f"ROS_STATE_DIR={tmp_path}/ipc\nROS_STATE_TOPIC=/panda_hardware/state\n")
    return Decisions("hammer",task_path("hammer"),site,None,task_stream=True)


@pytest.mark.parametrize("center",[CENTER,CENTER+[.028,-.017,0.]])
def test_freeze_and_track(tmp_path,decisions,center):
    d = decisions
    history = StateHistory(d.pads)
    history.status = "disarmed"
    setup = Initialization(d,tmp_path)
    d.preview = SimpleNamespace(task="hammer",source="native_sac")
    DecisionClock(d, task_stream=True, setup=setup)
    row = dict(tcp_base_m=[.435,-.038,.08875],width_m=.08,robot_state=dict(controller_status="disarmed"))
    f,mask = synthetic(center)
    tracker = NailTracker(SimpleNamespace(detect=lambda _: SimpleNamespace(confidence=.97,mask=mask)), d.nail)

    def sample(i, reversed_head=False):
        stamp = i*125000000
        img = replace(f,frame_number=i,timestamp_ns=stamp,acquisition_monotonic_ns=stamp)
        obj = poses("hammer",i)
        rotation = np.diag([-1,-1,1]) if reversed_head else np.eye(3)
        obj["hammer_body"].T_frame_object[:3,:3] = XFORM[:3,:3].T @ rotation
        obj["hammer_body"].T_frame_object[:3,3] = [0.,0.,.6]
        obj["nail_disk"] = tracker.process_frame(img)
        assert obj["nail_disk"].valid
        packet = SimpleNamespace(frame=img,poses=obj)
        return setup.sample(packet,row,(0,1),history,stamp)

    for i in range(1,11):
        assert d.episode.goal is None and d.nail.zero is None
        assert not sample(i)
    assert setup.phase == "ready"
    data = json.loads((tmp_path/"setup.json").read_text())
    np.testing.assert_allclose(data["goal_base_m"], center-[.034,0,0],atol=.001)
    np.testing.assert_allclose(data["nail_initialization"]["zero_base_m"],center,atol=.001)
    np.testing.assert_allclose(d.episode.axis,[0.,-1.,0.])
    assert data["hammer_orientation"]["initial_angle_deg"] < .1
    with pytest.raises(ValueError, match="Hammer orientation"):
        sample(11, reversed_head=True)
    assert not json.loads((tmp_path/"setup.json").read_text())["setup_valid"]
    frozen = d.nail.zero.copy()
    goal = d.episode.goal.copy()
    for travel in (.0,.034,.05):
        f,mask = synthetic(center-[travel,0,0])
        pose = d.nail.estimate(f,mask)
        np.testing.assert_allclose((XFORM@pose)[:3,3],center-[travel,0,0],atol=.001)
    with pytest.raises(RuntimeError, match="Nail moved"):
        sample(11)
    with pytest.raises(RuntimeError,match="already frozen"):
        d.nail.freeze(center)
    with pytest.raises(ValueError,match="stroke"):
        d.nail.estimate(*synthetic(center-[.06,0,0]))
    np.testing.assert_array_equal(frozen,d.nail.zero)
    np.testing.assert_array_equal(goal,d.episode.goal)


@pytest.mark.parametrize("bad",["missing","partial","tilted","small","wrong_height","holes"])
def test_invalid_face(decisions,bad):
    f,mask = synthetic(CENTER+[0.,0.,.04 if bad=="wrong_height" else 0.],
                       tilt=.2 if bad=="tilted" else 0.,radius=.02 if bad=="small" else .040)
    if bad == "missing":
        mask[:] = False
    if bad == "partial":
        mask[:,:100] = False
    if bad == "holes":
        f.depth_m[:] = 0.
    with pytest.raises(ValueError):
        decisions.nail.estimate(f,mask)
    assert decisions.nail.zero is None and decisions.episode.goal is None


def test_policy_build_shares_auto_axis_without_local_file(tmp_path, decisions, monkeypatch):
    from contextlib import nullcontext
    from scripts import lab_perception as cli
    camera = tmp_path / "camera.yaml"
    camera.write_text(json.dumps({"live":{"camera":{"frame_id":"camera"},"source":{"no_frame_timeout_s":10}}}))
    monkeypatch.setattr(cli,"validate_camera",lambda _: object())
    monkeypatch.setattr(cli,"LiveFrameSource",lambda *a,**kw: nullcontext([]))
    monkeypatch.setattr(cli,"nail_axis",lambda _: pytest.fail("tried to load fixed axis"))
    monkeypatch.setattr(cli.LabPipeline, "build", lambda *a, axis, task_config: (axis, task_config))
    monkeypatch.setattr(cli, "LabPolicy", lambda *a, **kw: SimpleNamespace(
        source="native_sac", task="hammer", config=kw["task_config"]))
    def live(frames,build,d,output,limit,**kw):
        axis, config = build()
        assert kw["task_stream"] and axis is d.nail
        assert config is d.preview.config and config["training_goal"] is d.episode.spec
        assert d.nail.zero is None and d.episode.goal is None
        assert "nail_axis_config" not in json.loads((output/"experiment.json").read_text())["config_sha256"]
        raise RuntimeError("checked startup")
    monkeypatch.setattr(cli,"run_live",live)
    monkeypatch.setattr(cli,"update_csv",lambda *a: None)
    monkeypatch.setenv("PANDA_PARENT_SUMMARY","1")
    with pytest.raises(RuntimeError,match="checked startup"):
        cli.run_perception("hammer",episode=task_path("hammer"),output=tmp_path/"run",
                           live=camera,checkpoint=task_path("hammer"),task_stream=True,
                           calibration=tmp_path/"site")


@pytest.mark.parametrize("deg,narrow,expected", [
    (4.9, False, "accepted"), (5.1, False, "angle_exceeded"),
    (0., True, "insufficient_spread"), (6., True, "insufficient_spread+angle_exceeded"),
])
def test_nail_fit_report(decisions, tmp_path, deg, narrow, expected):
    import cv2
    from panda_deployment.perception.nail_diagnostics import NailDiagnostics, summarize

    f, mask = synthetic(tilt=np.tan(np.deg2rad(deg)))
    if narrow:
        f.depth_m[:, :86] = 0
        f.depth_m[:, 114:] = 0
    detection = SimpleNamespace(confidence=.95, mask=mask)
    log = NailDiagnostics(tmp_path)
    tracker = NailTracker(SimpleNamespace(detect=lambda _: detection), decisions.nail, log)
    pose = tracker.process_frame(f)
    tracker.process_frame(replace(f, frame_number=f.frame_number + 1))
    row = json.loads((log.directory / "fit.jsonl").read_text().splitlines()[0])
    assert row["result"] == expected, row
    assert row["angle_deg"] == pytest.approx(deg, abs=.01)
    assert (row["minor_mm"] < 9.) == narrow
    assert row["residual_rms_mm"] < .001
    assert pose.valid == (expected == "accepted")
    assert ("spread insufficient" in (pose.failure_reason or "")) == narrow
    assert ("angle exceeded" in (pose.failure_reason or "")) == (deg > 5)
    assert cv2.imread(str(log.directory / (expected + ".png"))).shape == (440, 960, 3)
    assert len(list(log.directory.glob("*.png"))) == 1
    summary = summarize(log.directory)
    assert summary["outcomes"] == {expected: 2}
    assert ("angle_deg" in summary) == (not narrow)
    assert summary["angle_exceeded_with_adequate_spread"] == (2 if deg > 5 and not narrow else 0)


def test_no_stale_fit_after_detection_loss_or_freeze(decisions, tmp_path):
    from panda_deployment.perception.nail_diagnostics import NailDiagnostics

    f, mask = synthetic()
    detection = SimpleNamespace(confidence=.95, mask=mask)
    items = iter([detection, None, detection])
    log = NailDiagnostics(tmp_path)
    tracker = NailTracker(SimpleNamespace(detect=lambda _: next(items)), decisions.nail, log)
    assert tracker.process_frame(f).valid
    assert not tracker.process_frame(f).valid
    decisions.nail.freeze(CENTER)
    assert tracker.process_frame(f).valid
    ok, missing = map(json.loads, (log.directory / "fit.jsonl").read_text().splitlines())
    assert ok["result"] == "accepted" and missing["result"] == "no_mask"
    assert "angle_deg" not in missing


def test_camera_only_nail_diagnosis(tmp_path, monkeypatch, capsys):
    import sys
    from contextlib import nullcontext
    from scripts import hammer_nail_diagnose as cli

    f, mask = synthetic(tilt=.1)
    local = tmp_path / "configs/local"
    local.mkdir(parents=True)
    (local / "camera.yaml").write_text(json.dumps({"live": {"camera": {"frame_id": "camera"}}}))
    (local / "calibration.yaml").write_text(json.dumps(dict(
        camera_frame="camera", status="calibrated", reference="synthetic", T_base_camera=XFORM.tolist())))
    monkeypatch.setattr(cli, "ROOT", tmp_path)
    monkeypatch.setattr(cli, "validate_camera", lambda _: object())
    monkeypatch.setattr(cli, "LiveFrameSource", lambda *a, **kw: nullcontext([f, f, f]))
    monkeypatch.setattr(cli, "resources", lambda *_: (
        dict(objects={"nail_disk": {}}, device="cpu", confidence=.3), {"nail_disk": (None, "nail.pt", "nail")}))
    monkeypatch.setitem(sys.modules, "ultralytics", SimpleNamespace(YOLO=lambda _: object()))
    monkeypatch.setattr(cli, "InstanceMask", lambda *a, **kw: SimpleNamespace(
        detect=lambda _: SimpleNamespace(confidence=.97, mask=mask)))
    monkeypatch.setattr(sys, "argv", ["test", "--frames", "2"])
    cli.main()
    output, = (tmp_path / "outputs").iterdir()
    report = json.loads((output / "nail_diagnostics/summary.json").read_text())
    assert report["frames"] == report["angle_exceeded_with_adequate_spread"] == 2
    assert report["angle_only_counts_deg"]["5"] == 0
    assert report["angle_only_counts_deg"]["6"] == 2
    capsys.readouterr()
    monkeypatch.setattr(sys, "argv", ["test", "--report", str(output)])
    monkeypatch.setattr(cli, "capture", lambda *_: pytest.fail("unexpected camera access"))
    cli.main()
    assert json.loads(capsys.readouterr().out) == report
