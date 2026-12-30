import io
import json
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from panda_deployment.lab_tasks import DYNAMIC_TASKS, ROOT, TASKS
from panda_deployment.perception.interfaces import TrackingStatus
from panda_deployment.perception.lab_pipeline import LabPipeline, InstanceMask, resources
from panda_deployment.perception.segmenter import MaskValidationConfig, Segmentation
from panda_deployment.perception.task_observation import TaskObservationBuilder
from panda_deployment.perception.tracker import PerceptionPipeline

from scripts import lab_perception as cli

from helpers.perception import T, CAL, GOAL, frame, poses


@pytest.mark.parametrize("task", TASKS)
def test_contract_and_cad(task):
    cfg, targets = resources(task, ROOT / "configs/lab_perception.yaml")
    assert set(targets) == set(poses(task))
    builder = TaskObservationBuilder(task, CAL, GOAL)
    first = builder.observe(frame(), poses(task), [0.3, 0.1, 0.2], 0.0425)
    assert first.dtype == np.float32 and first.shape == (39,)
    np.testing.assert_allclose(first[:7], [-0.1, 0.46, 0.2, 0.5, 0, 0.26, 2])
    np.testing.assert_array_equal(first[:18], first[18:36])
    np.testing.assert_allclose(first[36:], GOAL)
    quat = [0, 0, 2**-0.5, 2**-0.5]
    np.testing.assert_allclose(first[7:11], 0 if task.startswith("window") else quat)
    np.testing.assert_allclose(first[11:18], [0, 1.26, 2, *quat] if task == "hammer" else 0)
    second = builder.observe(frame(1), poses(task, 1), [0, 0, 0], 0)
    np.testing.assert_array_equal(first[:18], second[18:36])
    with pytest.raises(ValueError, match="Duplicate"):
        builder.observe(frame(1), poses(task, 1), [0, 0, 0], 0)


def test_measured_hammer_grip_is_the_expert_origin():
    from panda_deployment.perception.hammer_pose import parts

    model = parts()
    np.testing.assert_allclose(np.ptp(np.concatenate(list(model.values()))[:, 1]), .190)
    np.testing.assert_allclose(np.ptp(model["red"][:, 1]), .048)
    grip = model["red"].mean(axis=0)
    np.testing.assert_allclose(grip, np.zeros(3), atol=1e-9)
    np.testing.assert_allclose(model["head"].mean(axis=0) - grip, [0., .075, 0.], atol=1e-9)
    builder = TaskObservationBuilder("hammer", CAL, GOAL)
    objects = poses("hammer")
    cad = objects["hammer_body"].T_frame_object
    cad[:2, :2] = [[0., -1.], [1., 0.]]
    expected = builder.world_camera @ cad @ np.r_[grip, 1.]
    obs = builder.observe(frame(), objects, [0]*3, 0)
    np.testing.assert_allclose(obs[4:7], expected[:3], atol=1e-7)


def test_offset_and_symmetry():
    off = np.eye(4)
    off[0, 3] = 0.012
    builder = TaskObservationBuilder("push_cuboid", CAL, GOAL, cad_from_task={"cuboid": off},
                                     stabilize_yaw=True)
    a = builder.observe(frame(), poses("push_cuboid"), [0]*3, 0)
    assert a[5] == pytest.approx(0.272)
    b = poses("push_cuboid", 1)
    b["cuboid"].T_frame_object[:2, :2] *= -1
    np.testing.assert_allclose(builder.observe(frame(1), b, [0]*3, 0)[7:11], a[7:11])


def test_hammer_stale_second_target_invalidates_history():
    builder = TaskObservationBuilder("hammer", CAL, GOAL)
    builder.observe(frame(), poses("hammer"), [0]*3, 0)
    bad = poses("hammer", 1)
    bad["nail_disk"] = poses("hammer")["nail_disk"]
    with pytest.raises(ValueError, match="unsynchronized"):
        builder.observe(frame(1), bad, [0]*3, 0)
    obs = builder.observe(frame(2), poses("hammer", 2), [0]*3, 0)
    np.testing.assert_array_equal(obs[:18], obs[18:36])
    with pytest.raises(ValueError, match="calibration"):
        TaskObservationBuilder("hammer", dict(CAL, status="uncalibrated"), GOAL)


class Tensor:
    def __init__(self, value):
        self.value = np.array(value)
    def detach(self):
        return self
    def cpu(self):
        return self
    def numpy(self):
        return self.value


def test_mask_rejects_grip_and_ambiguity():
    model = SimpleNamespace(task="segment", names={0: "hammer_grip"})
    with pytest.raises(ValueError, match="hammer_body"):
        InstanceMask(model, "hammer_body", "cpu", 0.3, MaskValidationConfig())
    result = SimpleNamespace(boxes=SimpleNamespace(conf=Tensor([0.9, 0.8])),
                             masks=SimpleNamespace(data=Tensor(np.ones((2, 10, 10)))))
    model.names = {0: "hammer_body"}
    calls = []
    miss_at_640 = False

    def predict(**kwargs):
        calls.append(kwargs)
        if miss_at_640 and kwargs["imgsz"] == 640:
            return [SimpleNamespace(masks=None, boxes=None)]
        return [result]

    model.predict = predict
    detector = InstanceMask(model, "hammer_body", "cpu", 0.3, MaskValidationConfig())
    with pytest.raises(ValueError, match="Ambiguous"):
        detector.detect(frame())
    result.masks.data.value[1] = 0
    assert detector.detect(frame()).confidence == 0.9
    assert [c["imgsz"] for c in calls] == [640, 640]
    calls.clear()
    miss_at_640 = True
    assert detector.detect(frame()).confidence == .9
    assert [c["imgsz"] for c in calls] == [640, 1280]
    assert all(c["conf"] == .30 and c["retina_masks"] for c in calls)
    assert calls[0]["source"] is calls[1]["source"]

    # Disconnected fingertip and body belong to a single YOLO instance.
    pixels = result.masks.data.value[0]
    pixels[7:9] = 0
    detection = detector.detect(frame())
    assert detection.mask.shape == (10, 10)
    assert detection.mask[:7].all() and not detection.mask[7:].any()
    model.names = {0: "nail"}
    miss_at_640 = False
    nail = InstanceMask(model, "nail", "cpu", .30, MaskValidationConfig())
    assert nail.detect(frame()).mask[9].all()
    # The detached fragment cannot supply pixels to pass minimum area.
    pixels[4:7] = 0
    calls.clear()
    assert detector.detect(frame()) is None
    assert [c["imgsz"] for c in calls] == [640]
    pixels[:7] = 1
    result.boxes.conf.value[0] = .29
    assert detector.detect(frame()) is None


@pytest.mark.parametrize("name", ["nail", "red_cube", "red_button", "cuboid"])
def test_other_masks_only_use_default_size(name):
    received = []
    model = SimpleNamespace(task="segment", names={0: name},
                            predict=lambda **params: received.append(params))
    detector = InstanceMask(model, name, "cpu", .30, MaskValidationConfig())
    assert detector.detect(frame()) is None
    assert [p["imgsz"] for p in received] == [640]


def test_window_marker_retry_preserves_score_and_ambiguity_checks():
    name = "window_handle_marker"
    scores = {640: [.2079], 1280: [.8648, .1524]}
    calls = []

    def predict(**kwargs):
        calls.append(kwargs)
        values = scores[kwargs["imgsz"]]
        return [SimpleNamespace(boxes=SimpleNamespace(conf=Tensor(values)),
                                masks=SimpleNamespace(data=Tensor(np.ones((len(values), 10, 10)))))]

    model = SimpleNamespace(task="segment", names={0: name}, predict=predict)
    detector = InstanceMask(model, name, "cpu", .30, MaskValidationConfig())
    assert detector.detect(frame()).confidence == .8648
    assert [c["imgsz"] for c in calls] == [640, 1280]
    assert calls[0]["source"] is calls[1]["source"]
    assert all(c["conf"] == .30 for c in calls)
    scores[1280][1] = .7
    with pytest.raises(ValueError, match="Ambiguous"):
        detector.detect(frame())
    calls.clear()
    scores[640] = [.8]
    assert detector.detect(frame()).confidence == .8
    assert [c["imgsz"] for c in calls] == [640]


def test_replay_dual_registration_loss_and_recovery(tmp_path):
    class Fake:
        def detect(self, f):
            if f.frame_number == 1:
                return None
            return Segmentation(np.ones((10, 10), bool), 0.9)
        def register(self, f, mask):
            return T()
        def track(self, f):
            return T(0.01 * f.frame_number)
    nail = Fake()
    nail.track = lambda f: T(2)
    hammer = Fake()
    pipeline = LabPipeline("hammer", {k: PerceptionPipeline(k, f, f)
                                      for k, f in [("hammer_body", hammer), ("nail_disk", nail)]})
    (tmp_path / "site").write_text(json.dumps(CAL))
    (tmp_path / "episode").write_text(json.dumps(dict(task="hammer", goal_world_m=GOAL, decisions="states")))
    (tmp_path / "states").write_text("\n".join(json.dumps(dict(frame_number=i, tcp_base_m=[i,0,0],
                                                              width_m=0.05)) for i in range(3)))
    decisions = cli.Decisions("hammer", tmp_path / "episode", tmp_path / "site", True)
    log = io.StringIO()
    cli.run(map(frame, range(3)), pipeline, decisions, log, None)
    a, b, c = map(json.loads, log.getvalue().splitlines())
    assert len(a["observation"]) == 39
    assert b["poses"]["hammer_body"]["status"] == "tracked"
    assert "observation_error" in b and "observation" not in b
    assert c["poses"]["nail_disk"]["status"] == "reregistered"
    assert c["observation"][:18] == c["observation"][18:36]


def test_replay_history_uses_decisions_and_skips_failed_intermediate_frames(tmp_path):
    (tmp_path / "site").write_text(json.dumps(CAL))
    (tmp_path / "episode").write_text(json.dumps(dict(task="reach", goal_world_m=GOAL, decisions="states")))
    (tmp_path / "states").write_text("\n".join(json.dumps(dict(frame_number=i, tcp_base_m=[i,0,0],
                                                              width_m=0)) for i in (0, 2, 4)))
    decisions = cli.Decisions("reach", tmp_path / "episode", tmp_path / "site", True)
    a = decisions.sample(frame(), poses("reach"))["observation"]
    assert not decisions.sample(frame(1), poses("reach", 1))
    b = decisions.sample(frame(2), poses("reach", 2))["observation"]
    assert b[18:36] == a[:18]
    lost = replace(poses("reach", 3)["cube"], valid=False, T_frame_object=None,
                   status=TrackingStatus.TRACKING_FAILED)
    assert not decisions.sample(frame(3), {"cube": lost})
    c = decisions.sample(frame(4), poses("reach", 4))["observation"]
    assert c[18:36] == c[:18]


def test_live_state_rejects_stale_frames_open_gripper_and_fixed_hammer_proxy(tmp_path, monkeypatch):
    (tmp_path / "site").write_text(json.dumps(CAL))
    episode = tmp_path / "episode"
    episode.write_text(json.dumps(dict(task="reach", goal_world_m=GOAL, ipc_directory="ipc",
                                       tcp_offset_ee_m=[0,0,-0.07])))
    decisions = cli.Decisions("reach", episode, tmp_path / "site", None)
    now = iter([300000000, 500000000, 700000000])
    monkeypatch.setattr("panda_deployment.lab_episode.time", SimpleNamespace(monotonic_ns=lambda: next(now)))
    assert "observation_error" in decisions.sample(replace(frame(), acquisition_monotonic_ns=1), poses("reach"))
    state = dict(failure_code=None, gripper_opening_ratio=0.1, tcp_position_base_m=[0]*3,
                 gripper_width_m=0.0085)
    decisions.reader.sample = lambda stamp: (state, None)
    assert "observation_error" in decisions.sample(replace(frame(1), acquisition_monotonic_ns=500000000),
                                                    poses("reach", 1))
    state.update(gripper_width_m=0, gripper_opening_ratio=0)
    assert "observation" in decisions.sample(replace(frame(2), acquisition_monotonic_ns=700000000),
                                             poses("reach", 2))
    episode.write_text(json.dumps(dict(task="hammer", goal_world_m=GOAL)))
    with pytest.raises(ValueError, match="dynamic"):
        cli.Decisions("hammer", episode, tmp_path / "site", None)


def test_registered_checkpoint_integrity(tmp_path):
    import yaml
    cfg = yaml.safe_load((ROOT / "configs/lab_perception.yaml").read_text())
    path = tmp_path / "fake.pt"
    path.write_bytes(b"wrong model")
    cfg["objects"]["cuboid"]["checkpoint"] = str(path)
    config = tmp_path / "profile.yaml"
    config.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match="checksum mismatch"):
        resources("push_cuboid", config)
    cfg["objects"]["cuboid"]["class"] = "red_cube"
    config.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match="Registry mismatch"):
        resources("push_cuboid", config)


def test_cuboid_nms_setting():
    cfg, _ = resources("push_cuboid", ROOT / "configs/lab_perception.yaml")
    received = {}
    model = SimpleNamespace(task="segment", names={0: "cuboid"},
                            predict=lambda **params: received.update(params))
    detector = InstanceMask(model, "cuboid", "cpu", cfg["confidence"], MaskValidationConfig(),
                            nms_iou=cfg["objects"]["cuboid"]["nms_iou"])
    assert detector.detect(frame()) is None
    assert received["iou"] == 0.50 and received["conf"] == 0.30


def test_foundationpose_site_config(tmp_path, monkeypatch):
    import yaml
    from panda_deployment.perception.lab_pipeline import foundationpose_runtime

    site = tmp_path / "site.yaml"
    build = tmp_path / "cpp"
    build.mkdir()
    (tmp_path / "estimater.py").touch()
    weights = tmp_path / "weights"
    for run in ("2024-01-11-20-02-45", "2023-10-28-18-33-37"):
        (weights / run).mkdir(parents=True)
        for name in ("config.yml", "model_best.pth"):
            (weights / run / name).touch()
    site.write_text(yaml.safe_dump(dict(repository=str(tmp_path), cpp_build=str(build),
                                        conda_env="test-lab-env", weights=None)))
    cfg = {"foundationpose_config": str(site)}
    monkeypatch.setenv("CONDA_DEFAULT_ENV", "other")
    with pytest.raises(ValueError, match="conda activate test-lab-env"):
        foundationpose_runtime(cfg)
    monkeypatch.setenv("CONDA_DEFAULT_ENV", "test-lab-env")
    assert foundationpose_runtime(cfg) == (tmp_path, weights, build)
    assert foundationpose_runtime(dict(repository=str(tmp_path), weights=str(weights))) == (
        tmp_path, weights, None)
    (weights / run / "model_best.pth").unlink()
    with pytest.raises(ValueError, match="model_best.pth"):
        foundationpose_runtime(cfg)


def test_nail_axis_depth_and_history():
    from panda_deployment.perception.nail_axis import NailAxis, NailTracker
    zero = np.array([[0, -1, 0, 0], [0, 0, 1, 0], [-1, 0, 0, 1], [0, 0, 0, 1]], float)
    axis = NailAxis("camera", zero)
    mask = np.ones((10, 10), bool)
    tracker = NailTracker(SimpleNamespace(detect=lambda f: Segmentation(mask, 0.9)), axis)
    builder = TaskObservationBuilder("hammer", CAL, GOAL)
    previous = None
    for n, travel in enumerate([0, .034, .050]):
        f = replace(frame(n), K=np.array([[300., 0, 5], [0, 300, 5], [0, 0, 1]]))
        f.depth_m[:] = .995 + travel
        f.depth_m[0] = 0
        f.depth_m[1] = 1.5
        p = tracker.process_frame(f)
        assert p.valid
        assert p.status == (TrackingStatus.TRACKED if n else TrackingStatus.REGISTERED)
        np.testing.assert_allclose(p.T_frame_object[:3, 3], [0, 0, 1 + travel])
        both = poses("hammer", n)
        both["nail_disk"] = p
        obs = builder.observe(f, both, [0, 0, 0], .04)
        np.testing.assert_allclose(obs[11:14], [0, .26, 2 + travel])
        if n:
            np.testing.assert_array_equal(obs[18:36], previous[:18])
        previous = obs
    for bad in (0., 1.09):
        f.depth_m[:] = bad
        assert tracker.process_frame(f).T_frame_object is None
    f.depth_m[:] = 1.
    assert not tracker.process_frame(replace(f, frame_id="other")).valid
    assert tracker.process_frame(f).status == TrackingStatus.REGISTERED


def test_oblique_nail_face():
    from panda_deployment.perception.nail_axis import NailAxis
    zero = np.array([[.6, -.8, 0, 0], [0, 0, 1, 0], [-.8, -.6, 0, 1], [0, 0, 0, 1]])
    axis = NailAxis("camera", zero)
    f = replace(frame(), K=np.array([[500., 0, 5], [0, 500, 5], [0, 0, 1]]))
    f.depth_m[:] = (-.8 + .005 - .02) / (.6 * (np.arange(10) - 5) / 500 - .8)
    pose = axis.estimate(f, np.ones((10, 10), bool))
    np.testing.assert_allclose(pose[:3, 3], [-.012, 0, 1.016], atol=1e-6)
    with pytest.raises(ValueError, match="Measure"):
        NailAxis.load(ROOT / "configs/nail_axis.example.yaml")


def test_hammer_build_uses_one_foundationpose(monkeypatch, tmp_path):
    import sys
    import panda_deployment.perception.lab_pipeline as lab
    checkpoint = tmp_path / "fake"
    checkpoint.touch()
    targets = {k: (k, checkpoint, label) for k, label in
               [("hammer_body", "hammer_body"), ("nail_disk", "nail")]}
    cfg = dict(device="cpu", confidence=.3, objects={k: {} for k in targets})
    monkeypatch.setattr(lab, "resources", lambda *_, **kw: (cfg, targets))
    monkeypatch.setattr(lab, "foundationpose_runtime", lambda _: (tmp_path, tmp_path, None))
    monkeypatch.setattr(lab, "nail_axis", lambda _: SimpleNamespace(estimate=lambda *_: None))
    models = iter(SimpleNamespace(task="segment", names={0: label}) for _, _, label in targets.values())
    monkeypatch.setitem(sys.modules, "ultralytics", SimpleNamespace(YOLO=lambda _: next(models)))
    calls = []
    def fake_estimator(config):
        calls.append(config.mesh)
        return SimpleNamespace(register=lambda *_: None, track=lambda *_: None)
    monkeypatch.setattr(lab, "FoundationPoseEstimator", fake_estimator)
    pipeline = lab.LabPipeline.build("hammer", None, tmp_path)
    assert calls == ["hammer_body"]
    assert pipeline.pipelines["hammer_body"].config.pose.max_rotation_step_deg == 90.
    assert isinstance(pipeline.pipelines["nail_disk"], lab.NailTracker)
    pipeline.pipelines["nail_disk"].axis.estimate()
    pipeline.pipelines["hammer_body"].estimator.track()
    assert set(pipeline.stage_ms) == {"nail_depth", "fp_track"}


@pytest.mark.parametrize("task", TASKS)
def test_mock_replay_log_cannot_drive_ros(task, tmp_path):
    from scripts.ros_state_reader import valid_policy, live_policy_rows
    from panda_deployment.lab_policy import LabPolicy

    (tmp_path / "site").write_text(json.dumps(CAL))
    (tmp_path / "episode").write_text(json.dumps(dict(task=task, goal_world_m=GOAL, decisions="states")))
    width = .02125 if task in DYNAMIC_TASKS else 0
    (tmp_path / "states").write_text("\n".join(json.dumps(dict(
        frame_number=i, tcp_base_m=[.45, 0, .1], width_m=width)) for i in [0, 1]))
    decisions = cli.Decisions(task, tmp_path / "episode", tmp_path / "site", True,
                              preview=LabPolicy(task, mock=True))
    pipeline = SimpleNamespace(process_frame=lambda f: poses(task))  # stale on second frame
    path = tmp_path / "frames.jsonl"
    path.touch()
    rows = live_policy_rows(path)
    assert next(rows) is None
    with path.open("w") as log:
        cli.run([frame(), frame(1)], pipeline, decisions, log, None)
    a, b = map(json.loads, path.read_text().splitlines())
    assert "policy" not in a and "observation_error" in b and "preview" not in b
    result = a["preview"]
    assert result["source"] == "mock" and result["execution_disabled"]
    assert not valid_policy(result) and not valid_policy(next(rows))
    rows.close()
    assert result["masked_action"] == [1, -1, 1, -.5 if task in DYNAMIC_TASKS else 1]
    np.testing.assert_allclose(result["target_tcp_base_m"], [.43, -.02, .12], atol=1e-6)


def test_preview_requires_explicit_source_and_valid_input():
    from panda_deployment.lab_policy import LabPolicy

    with pytest.raises(ValueError):
        LabPolicy("reach")
    with pytest.raises(ValueError):
        LabPolicy("reach", mock=True, checkpoint="missing")
    preview = LabPolicy("reach", mock=True)
    for invalid in [np.ones(39, np.float32), np.zeros(38, np.float32), np.full(39, np.nan, np.float32)]:
        with pytest.raises(ValueError):
            preview.predict(invalid)


def test_hammer_live_measured_pad_table(tmp_path, monkeypatch):
    (tmp_path / "site").write_text(json.dumps(CAL))
    (tmp_path / "ep").write_text(json.dumps(dict(task="hammer", goal_world_m="auto",
        ipc_directory="ipc", pad_offsets_by_width_m=[[0,0,0,-.07], [.08,0,0,-.05]])))
    axis = SimpleNamespace(camera="camera", zero=np.eye(4))
    session = cli.Decisions("hammer", tmp_path / "ep", tmp_path / "site", None, nail=axis)
    state = dict(failure_code=None, ee_position_base_m=[.4,0,.2], gripper_width_m=.04,
                 ee_quaternion_base_xyzw=[0,0,0,1])
    session.reader.sample = lambda stamp: (state, None)
    monkeypatch.setattr("panda_deployment.lab_episode.time", SimpleNamespace(monotonic_ns=lambda: 500000000))
    row = session.sample(replace(frame(), acquisition_monotonic_ns=500000000), poses("hammer"))
    np.testing.assert_allclose(row["observation"][:4], [0, .56, .14, .04/.085])
    np.testing.assert_allclose(row["observation"][36:], [0, .226, 1])


def test_replay_fault_stops_even_when_tracking_lost(tmp_path):
    (tmp_path / "site").write_text(json.dumps(CAL))
    (tmp_path / "ep").write_text(json.dumps(dict(task="reach", goal_world_m=GOAL, decisions="states")))
    (tmp_path / "states").write_text(json.dumps(dict(frame_number=0, tcp_base_m=[0]*3,
                                                      width_m=0, evidence=dict(blocked=True))))
    session = cli.Decisions("reach", tmp_path / "ep", tmp_path / "site", True)
    log = io.StringIO()
    pipeline = SimpleNamespace(process_frame=lambda f: {})
    summary = cli.run([frame(), frame(1)], pipeline, session, log, None)
    assert summary["frames"] == 1 and summary["status"] == "blocked"
    assert summary["task_success"] is False and summary["observation_errors"] == 1


def test_reach_success_streak_resets_on_loss_and_continues_replay(tmp_path):
    (tmp_path / "site").write_text(json.dumps(CAL))
    (tmp_path / "ep").write_text(json.dumps(dict(task="reach", goal_world_m=[0,.61,.1], decisions="states")))
    (tmp_path / "states").write_text("\n".join(json.dumps(dict(frame_number=i,
        tcp_base_m=[.45,0,.1], width_m=0)) for i in [0,1,3,4,5,6]))
    session = cli.Decisions("reach", tmp_path / "ep", tmp_path / "site", True,
                            preview=cli.LabPolicy("reach", mock=True))
    pipeline = SimpleNamespace(process_frame=lambda f: {} if f.frame_number == 2 else poses("reach", f.frame_number))
    log = io.StringIO()
    summary = cli.run(map(frame, range(7)), pipeline, session, log, None)
    assert summary["frames"] == 7 and summary["previews"] == 6
    assert summary["status"] == "stream_end" and summary["final_success"] is None
    assert "preview" in json.loads(log.getvalue().splitlines()[-1])


def test_shared_model_checked_once_per_batch_and_again_on_change(tmp_path, monkeypatch):
    import hashlib
    from pathlib import Path
    import yaml
    from panda_deployment.perception.assets import task_resources

    cfg = yaml.safe_load((ROOT / "configs/lab_perception.yaml").read_text())
    registry = json.loads((ROOT / cfg["registry"]).read_text())
    model = tmp_path / "cube.pt"
    model.write_bytes(b"fixture")
    cfg["objects"]["cube"]["checkpoint"] = str(model)
    registry["objects"]["cube"]["sha256"] = hashlib.sha256(model.read_bytes()).hexdigest()
    reg_path = tmp_path / "registry.json"
    cfg["registry"] = str(reg_path)
    reg_path.write_text(json.dumps(registry))
    profile = tmp_path / "profile.yaml"
    profile.write_text(yaml.safe_dump(cfg))

    reads = []
    read = Path.read_bytes
    def counted(path):
        reads.append(path)
        return read(path)

    monkeypatch.setattr(Path, "read_bytes", counted)
    tasks = ("reach", "push_cube")
    _, bindings = task_resources(tasks, profile)
    assert tuple(bindings) == tasks and reads.count(model) == 1
    model.write_bytes(b"changed")
    with pytest.raises(ValueError, match="checksum mismatch"):
        task_resources(tasks, profile)
    registry["objects"]["cube"]["tasks"] = ["reach"]
    reg_path.write_text(json.dumps(registry))
    model.write_bytes(b"fixture")
    with pytest.raises(ValueError, match="Registry mismatch for push_cube"):
        task_resources(tasks, profile)


def test_one_task_config_per_session(tmp_path, monkeypatch):
    from panda_deployment import lab_tasks
    from panda_deployment.lab_policy import LabPolicy

    task = "reach"
    config = lab_tasks.load_task(task)
    calibration = tmp_path / "calibration.yaml"
    calibration.write_text(json.dumps(CAL))
    episode = tmp_path / "episode.yaml"
    episode.write_text(json.dumps(dict(task=task, goal_world_m=GOAL, decisions="states")))
    (tmp_path / "states").write_text(json.dumps(dict(frame_number=1)))
    monkeypatch.setattr(lab_tasks, "load_task", lambda *a, **k: pytest.fail("task reloaded"))
    model = LabPolicy(task, mock=True, task_config=config)
    decisions = cli.Decisions(task, episode, calibration, True, preview=model, task_config=config)
    assert decisions.episode.spec is config["training_goal"]
    assert decisions.builder.targets == config["observation_targets"]
    _, targets = resources(task, ROOT / "configs/lab_perception.yaml", task_config=config)
    LabPipeline(task, targets, task_config=config)
    with pytest.raises(ValueError, match="mismatch"):
        LabPolicy("hammer", mock=True, task_config=config)
