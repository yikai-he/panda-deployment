"""Pre-authorization checks with synthetic camera and controller timestamps."""
import json
from panda_deployment.lab_tasks import DYNAMIC_TASKS, CLOSED_OFFSET
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from helpers.perception import CAL, T, frame, poses, state
from panda_deployment import lab_async
from panda_deployment.lab_episode import Decisions
from panda_deployment.lab_initialization import Initialization, stable_center, TIMEOUT_NS
from scripts.lab_perception import run_perception


def test_stability_rejects_drift_outliers_and_short_windows():
    stamps = np.arange(10) * 125000000
    xyz = np.zeros((10, 3))
    xyz[0] = 1
    result = stable_center(xyz, stamps)
    assert result["inliers"] == 9 and result["position_base_m"] == [0]*3
    assert stable_center(xyz, stamps // 2) is None
    xyz[1] = 1
    assert stable_center(xyz, stamps) is None
    xyz[:] = 0
    xyz[:, 0] = np.linspace(0, .005, 10)
    assert stable_center(xyz, stamps) is None
    xyz[:, 0] = [.003, -.003]*5
    assert stable_center(xyz, stamps) is None


class Scene:
    def __init__(self, path, task="push_cube", **settings):
        path.mkdir(exist_ok=True)
        self.n = 0
        self.calls = []
        self.task = task
        (path / "site").write_text(json.dumps(CAL))
        config = dict(task=task, goal_world_m="auto", ipc_directory="ipc",
                      tcp_offset_ee_m=[0, 0, -.07], table_z_base_m=.1)
        nail = None
        if task == "reach":
            del config["tcp_offset_ee_m"]
        if task == "button":
            config["tcp_offset_ee_m"] = CLOSED_OFFSET
        if task == "hammer":
            nail = SimpleNamespace(camera="camera", zero=T(1))
        if task in DYNAMIC_TASKS:
            config.update(tcp_offset_ee_m=None, pad_offsets_by_width_m=[[0,0,0,-.07], [.08,0,0,-.05]])
        config.update(settings)
        (path / "ep").write_text(json.dumps(config))
        policy = SimpleNamespace(task=task, source="bc", task_id=0,
                                 act=lambda obs: self.calls.append(obs.copy()) or np.zeros(4))
        d = Decisions(task, path / "ep", path / "site", None, preview=policy, nail=nail, task_stream=True)
        self.history = lab_async.StateHistory(d.pads)
        self.latest = lab_async.Latest(d.builder.targets)
        self.setup = Initialization(d, path)
        self.clock = lab_async.DecisionClock(d, task_stream=True, setup=self.setup)

    def tick(self, x=0, status="disarmed", epoch=0, steps=0, lag=0, start=0):
        self.n += 1
        stamp = self.n * 125000000
        self.history.add(dict(state(stamp), status="ok", controller_sequence=self.n,
                              controller_status=status, task_steps=steps, task_start_sequence=start))
        f = replace(frame(self.n), acquisition_monotonic_ns=stamp-lag, stream_epoch=epoch)
        if self.task == "reach":
            x += .45  # synthetic camera translation adds another 100 mm in Base
        tracked = {k: replace(v, T_frame_object=T(x+i)) for i, (k,v) in enumerate(poses(self.task, self.n).items())}
        if self.task == "button":
            tracked["button_cap"].T_frame_object[:3, 3] = [.510+x, -.038, -.740]
        self.latest.publish(f, tracked, 1)
        return self.clock.tick(self.latest.read(), self.history, stamp)

    def hold(self, **kw):
        for _ in range(11):
            assert "policy" not in self.tick(**kw)
        assert not self.calls and self.setup.episode.steps == 0


@pytest.mark.parametrize("task,goal", [
    ("push_cube", [.1,.11,2]), ("push_cuboid", [.25,0,2]), ("reach", [.55,0,.25]),
    ("button", [.610,-.038,.245]), ("window_open", [.23,0,2]), ("window_close", [.18,0,2]),
    ("hammer", [1.066,0,2])])
def test_auto_before_authorization(tmp_path, task, goal):
    scene = Scene(tmp_path, task)
    scene.hold()
    data = json.loads((tmp_path / "setup.json").read_text())
    assert data["setup_valid"] and data["goal_source"] == "auto"
    assert all(item["samples"] == 10 for item in data["initial"].values())
    assert (tmp_path / "setup.png").stat().st_size
    np.testing.assert_allclose(data["goal_base_m"], goal)


@pytest.mark.parametrize("mm", [None, "150", "200"])
def test_push_distance(tmp_path, monkeypatch, mm):
    monkeypatch.delenv("PANDA_PUSH_DISTANCE_MM", raising=False)
    if mm is not None:
        monkeypatch.setenv("PANDA_PUSH_DISTANCE_MM", mm)
    scene = Scene(tmp_path, "push_cuboid")
    scene.hold()
    data = json.loads((tmp_path / "setup.json").read_text())
    distance = int(mm or "150")
    assert data["push_distance_mm"] == distance
    assert data["training_push_distance_mm"] == 200
    assert scene.setup.episode.radius == .06
    np.testing.assert_allclose(data["goal_base_m"], [.1 + distance / 1000, 0, 2])
    scene.setup.episode.freeze_goal(np.ones(3))
    np.testing.assert_allclose(scene.setup.episode.goal, data["goal_world_m"])


@pytest.mark.parametrize("task,settings,mm", [
    ("push_cuboid", {}, "60"), ("push_cuboid", {}, "nan"),
    ("push_cuboid", {"goal_mode": "capture"}, "150"),
    ("push_cuboid", {"goal_world_m": [0, .6, .1]}, "150"), ("reach", {}, "150"),
])
def test_reject_inapplicable_distance(tmp_path, monkeypatch, task, settings, mm):
    monkeypatch.setenv("PANDA_PUSH_DISTANCE_MM", mm)
    with pytest.raises(ValueError, match="PANDA_PUSH_DISTANCE_MM"):
        Scene(tmp_path, task, **settings)


def test_capture_and_reference(tmp_path, monkeypatch):
    s = Scene(tmp_path, goal_mode="capture")
    s.hold(x=.2)
    assert s.setup.phase == "placement" and not (tmp_path / "setup.json").exists()
    (tmp_path / "initial.ready").touch()
    s.hold()
    data = json.loads((tmp_path / "setup.json").read_text())
    np.testing.assert_allclose(data["goal_world_m"], [0,.46,2])
    monkeypatch.setattr(lab_async.time, "monotonic_ns", lambda: s.n * 125000000)
    assert "policy" in s.tick(.001, "armed")
    assert s.calls[0].shape == (39,)
    np.testing.assert_allclose(s.calls[0][36:], data["goal_world_m"])
    ref = Scene(tmp_path / "next", setup_from="../setup.json")
    ref.hold(x=.002)
    np.testing.assert_allclose(ref.setup.episode.goal, data["goal_world_m"])
    with pytest.raises(ValueError, match="5 mm"):
        Scene(tmp_path / "far", setup_from="../setup.json").hold(x=.007)
    with pytest.raises(ValueError, match="different task"):
        Scene(tmp_path / "other", "button", setup_from="../setup.json")


def test_abort_or_restart(tmp_path):
    s = Scene(tmp_path)
    for _ in range(8):
        s.tick()
    s.tick(epoch=1)
    s.tick(epoch=1)
    assert len(s.setup.samples) == 1
    with pytest.raises(TimeoutError):
        s.clock.tick(None, s.history, TIMEOUT_NS * 2)
    with pytest.raises(RuntimeError, match="Authorization"):
        s.tick(status="armed")
    assert not s.calls and not (tmp_path / "setup.json").exists()


def test_fixed_and_scene_change(tmp_path):
    s = Scene(tmp_path, goal_world_m=[.2,.3,.4])
    s.hold()
    np.testing.assert_allclose(s.setup.episode.goal, [.2,.3,.4])
    with pytest.raises(RuntimeError, match="moved"):
        s.tick(x=.02, status="armed")
    assert not s.calls


def test_setup_only_rejects_policy(tmp_path):
    with pytest.raises(ValueError, match="setup-only"):
        run_perception("reach", episode=tmp_path, output=tmp_path, live=tmp_path,
                       mock_policy=True, setup_only=True)


def test_setup_only_live_threads(tmp_path, monkeypatch):
    import time
    from scripts import lab_perception
    from panda_deployment.policy_state import RosPolicyState

    class Camera:
        dropped_frames = 0
        stopped = False

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def request_stop(self):
            self.stopped = True

        def __iter__(self):
            for i in range(300):
                if self.stopped:
                    break
                time.sleep(.025)
                yield replace(frame(i), acquisition_monotonic_ns=time.monotonic_ns() - 30000000)

    def sample(self, stamp):
        return dict(state(stamp), status="ok", controller_sequence=stamp,
                    controller_status="disarmed", task_steps=0), None

    def process(f):
        return {k: replace(v, T_frame_object=T()) for k, v in poses("push_cube", f.frame_number).items()}

    camera = Camera()
    monkeypatch.setattr(RosPolicyState, "sample", sample)
    monkeypatch.setattr(lab_perception, "validate_camera", lambda options: camera)
    monkeypatch.setattr(lab_perception, "LiveFrameSource", lambda backend, *, no_frame_timeout_s: backend)
    monkeypatch.setattr(lab_perception.LabPipeline, "build", lambda *args, **kwargs: SimpleNamespace(process_frame=process))
    (tmp_path / "site").write_text(json.dumps(CAL))
    (tmp_path / "camera").write_text("live: {camera: {frame_id: camera}}")
    (tmp_path / "ep").write_text(json.dumps(dict(task="push_cube", goal_world_m="auto",
                                                 ipc_directory="ipc", tcp_offset_ee_m=[0,0,-.07])))
    output = tmp_path / "out"
    assert run_perception("push_cube", live=tmp_path / "camera", episode=tmp_path / "ep",
                          calibration=tmp_path / "site", output=output, setup_only=True) == 0
    assert camera.stopped and (output / "setup.json").exists()
    assert json.loads((output / "episode.json").read_text())["status"] == "setup_complete"
    assert not (tmp_path / "summary.csv").exists()
    for line in (output / "frames.jsonl").read_text().splitlines():
        assert not {"policy", "preview", "action", "observation"}.intersection(json.loads(line))


def test_reach_recovers_same_stream_before_authorization(tmp_path):
    s = Scene(tmp_path, "reach")
    s.hold()
    original = s.setup.initial
    goal = s.setup.episode.goal.copy()
    s.latest.generation += 1
    for _ in range(9):
        assert s.tick(x=.003)["scheduler"] == "setup_rechecking"
    assert s.tick(x=.003)["scheduler"] == "setup_ready"
    assert s.setup.initial is original
    np.testing.assert_array_equal(s.setup.episode.goal, goal)
    assert not s.calls
    with pytest.raises(RuntimeError, match="moved"):
        s.tick(x=.011)


@pytest.mark.parametrize("change", ["stream", "robot", "armed", "early_grant"])
def test_reach_recovery_never_carries_over_authorization_or_session(tmp_path, change):
    s = Scene(tmp_path, "reach")
    s.hold()
    s.latest.generation += 1
    if change == "stream":
        s.tick(epoch=1)
    if change == "robot":
        s.history.generation += 1
    if change == "early_grant":
        s.tick()
    with pytest.raises(RuntimeError, match="changed|Authorization"):
        s.tick(epoch=int(change == "stream"), status="armed" if change in ("armed", "early_grant") else "disarmed")
    assert not s.calls


def test_reach_initial_window_can_recover_after_15_seconds(tmp_path):
    s = Scene(tmp_path, "reach")
    s.tick()
    for _ in range(130):
        s.n += 1
        assert s.clock.tick(None, s.history, s.n * 125000000)["scheduler"] == "initializing"
    assert not (tmp_path / "setup.json").exists()
    s.hold()
    assert s.setup.phase == "ready"
    assert not s.calls


def test_reach_setup_remains_bounded_and_blocks_early_grant(tmp_path):
    s = Scene(tmp_path, "reach")
    s.tick()
    with pytest.raises(TimeoutError, match="120 s"):
        s.clock.tick(None, s.history, 121_000_000_000)
    with pytest.raises(RuntimeError, match="Authorization"):
        s.tick(status="armed")
    assert not s.calls


def test_reach_auto_rejects_outside_workspace_before_ready(tmp_path):
    s = Scene(tmp_path, "reach")
    with pytest.raises(ValueError, match="outside Base TCP workspace"):
        s.hold(x=.22)
    assert not (tmp_path / "setup.json").exists()


@pytest.mark.parametrize("x", [-.065, .065])
def test_reach_frozen_goal_reaches_policy(tmp_path, x, monkeypatch):
    s = Scene(tmp_path, "reach", table_z_base_m=0.)
    s.hold(x=x)
    goal = json.loads((tmp_path / "setup.json").read_text())
    np.testing.assert_allclose(goal["goal_base_m"], [.55+x, 0., .15])
    monkeypatch.setattr(lab_async.time, "monotonic_ns", lambda: s.n * 125000000)
    assert "policy" in s.tick(x=x+.002, status="armed")
    np.testing.assert_allclose(s.calls[0][36:], [0., .71+x, .15], atol=1e-7)


@pytest.mark.parametrize("fixed,confirmed,limit", [(False,51,61), (False,199,200), (True,51,200)])
def test_success_budget(tmp_path, monkeypatch, fixed, confirmed, limit):
    if fixed:
        monkeypatch.setenv("PANDA_FIXED_HORIZON", "1")
    s = Scene(tmp_path, "push_cuboid")
    monkeypatch.setattr(lab_async.time, "monotonic_ns", lambda: s.n * 125000000)
    s.hold()
    s.tick(status="armed")
    for step in range(confirmed-2, confirmed+1):
        row = s.tick(.15, "moving", steps=step)
        if step < confirmed:
            assert "stop_step" not in row["policy"]
    assert s.clock.step_limit == limit
    assert row["policy"].get("stop_step", 200) == limit
    if limit > confirmed+1:
        assert s.tick(0, "moving", steps=confirmed+1)["policy"].get("stop_step", 200) == limit
    assert s.tick(0, "moving", steps=limit)["scheduler"] == "settling"
    final = s.tick(0, "disarmed", steps=limit)
    assert "policy" not in final
    report = s.setup.episode.metrics.report()
    assert report["evaluation_complete"] and report["episode_success"] and not report["final_success"]


@pytest.mark.parametrize("task", ["reach", "button", *DYNAMIC_TASKS])
def test_live_success_cap_ignores_pre_action_frames(tmp_path, monkeypatch, task):
    monkeypatch.delenv("PANDA_FIXED_HORIZON", raising=False)
    s = Scene(tmp_path, task)
    monkeypatch.setattr(lab_async.time, "monotonic_ns", lambda: s.n * 125000000)
    s.hold()
    s.tick(status="armed")
    index = 0 if task == "reach" else 11 if task == "hammer" else 4
    s.setup.episode.goal[:] = s.calls[-1][index:index+3]
    for _ in range(3):
        assert s.tick(status="armed")["episode"]["success_streak"] == 0
    for step in (1, 2, 3):
        row = s.tick(status="moving", steps=step)
        assert row["policy"].get("stop_step") == (13 if step == 3 else None)


@pytest.mark.parametrize("x,valid", [(.04, True), (.086, True), (.087, False), (.104, False)])
def test_button_target_margin_and_placement(tmp_path, x, valid):
    scene = Scene(tmp_path, "button")
    if valid:
        scene.hold(x=x)
    else:
        with pytest.raises(ValueError, match="outside usable TCP workspace"):
            scene.hold(x=x)
        assert scene.setup.phase != "ready"
    data = json.loads((tmp_path / "setup.json").read_text())
    assert data["setup_valid"] is valid
    assert (tmp_path / "setup.png").is_file()
    placement = data["placement"]
    assert not placement["in_training_range"]
    assert placement["goal_in_target_workspace"] is valid
    assert placement["shift_to_center_mm"] == pytest.approx([-1000*x,0])
    assert placement["goal_tcp_margins_mm"][0] == pytest.approx(90-1000*x)


def test_button_front_range_follows_expert():
    from panda_deployment.tasks.button import button_placement
    layout = dict(xy=[.610, -.038], spread=[.020, .120], yaw_half_range_deg=8)
    for y in (-.158, .082, -.159, .083):
        primary = dict(position_base_m=[.61, y, .22], rotation_base=np.eye(3))
        goal = np.array([.61, y, .205])
        report = button_placement(primary, goal, layout)
        assert button_placement(primary, goal) == report
        assert report["in_training_range"] == (-.158 <= y <= .082)
        assert "Y -158..82 mm" in report["message"]

@pytest.mark.parametrize("task", ["reach", "button", "push_cuboid", "window_open", "window_close", "hammer"])
def test_discard_camera_frame_straddling_first_grant(tmp_path, monkeypatch, task):
    scene = Scene(tmp_path, task)
    scene.hold()
    start = scene.n
    monkeypatch.setattr(lab_async.time, "monotonic_ns", lambda: scene.n * 125000000)
    crossing = scene.tick(status="armed", start=start, lag=43_869_326)
    assert crossing["scheduler"] == "arm_transition" and crossing["task_start_sequence"] == start
    assert "policy" not in crossing and not scene.calls and scene.clock.session is None
    assert "policy" in scene.tick(status="armed", start=start, lag=30_000_000)
    assert len(scene.calls) == 1


@pytest.mark.parametrize("steps,start", [(1, 11), (0, 10), (0, 12)])
def test_bad_arm_boundary_remains_unaligned(tmp_path, steps, start):
    scene = Scene(tmp_path, "reach")
    scene.hold()
    record = scene.tick(status="armed", steps=steps, start=start, lag=43_869_326)
    assert record["scheduler"] == "unaligned" and not scene.calls


def test_button_workspace_rejection_applies_even_to_setup_only(tmp_path):
    scene = Scene(tmp_path, "button")
    scene.setup.setup_only = True
    with pytest.raises(ValueError, match="outside usable TCP workspace"):
        scene.hold(x=.104)
    assert scene.setup.phase != "ready"
    assert not json.loads((tmp_path / "setup.json").read_text())["setup_valid"]
