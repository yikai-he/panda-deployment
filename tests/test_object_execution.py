"""Offline object task decisions, transport, limits and launcher tests."""
import json
import time
from collections import deque
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np
import pytest

from panda_deployment.control_protocol import ActionPreview, MotionResult, decode, encode
from panda_deployment.lab_async import DecisionClock, Latest, StateHistory
from panda_deployment.lab_tasks import DYNAMIC_TASKS, LAB_POLICY_IDS, OBJECT_TASKS
from scripts import lab_task, panda_hardware_controller as hc, ros_state_reader as reader

from helpers.perception import frame, poses, state, CAL, GOAL, session
from scripts import lab_perception as cli

SID = "a"*32
OFFSET = [0,0,.07486837 - .149]
TABLE = [[0,0,0,-.08], [.04,0,0,-.07], [.08,0,0,-.06]]


@pytest.mark.parametrize("task", OBJECT_TASKS)
def test_bound_site_cli(task, rig, monkeypatch, capsys):
    data = json.loads(rig.site.read_text())
    data.update(lab_task=task, tcp_offset_ee_m=OFFSET, measured_ee_speed_limit_m_s=.01,
                workspace_min_base_m=[.2,-.5,.1])
    if task in DYNAMIC_TASKS:
        data.pop("tcp_offset_ee_m")
        data.update(pad_offsets_by_width_m=TABLE, tcp_workspace_min_base_m=[.2,-.5,.02],
                    tcp_workspace_max_base_m=[.8,.5,.5], robotiq_max_speed=20, robotiq_max_force=5)
    rig.site.write_text(json.dumps(data))
    args = ["--task", task, "--limits", str(rig.site)]
    launch = Mock(return_value=0)
    monkeypatch.setattr(lab_task.subprocess, "call", launch)
    assert lab_task.main("controller", args) == 0
    assert json.loads(capsys.readouterr().out)["execution_disabled"]
    launch.assert_not_called()
    with pytest.raises(SystemExit):
        lab_task.main("controller", args+["--start", "--confirm-fci-and-collision-settings"])
    from panda_deployment import lab_tasks
    if task in DYNAMIC_TASKS:
        monkeypatch.setattr(lab_tasks, "DYNAMIC_TOOL", data)
    with pytest.raises(SystemExit):
        lab_task.main("controller", ["--task", task, "--start", "--confirm-fci-and-collision-settings"])
    launch.assert_not_called()
    for change in (dict(lab_task="reach"), dict(pad_offsets_by_width_m=None) if task in DYNAMIC_TASKS else dict(tcp_offset_ee_m=None), dict(offline_only=True),
                   dict(workspace_min_base_m=[.5,0,.2]), dict(measured_ee_speed_limit_m_s=None)):
        rig.site.write_text(json.dumps(dict(data, **change)))
        with pytest.raises(ValueError):
            hc.load_lab_controller(task, rig.site)


@pytest.mark.parametrize("task", OBJECT_TASKS)
@pytest.mark.parametrize("source", ["bc", "native_sac"])
@pytest.mark.parametrize("fixed", [False, True])
def test_decision_to_task_transport(task, source, tmp_path, monkeypatch, fixed):
    monkeypatch.setenv("PANDA_FIXED_HORIZON", str(int(fixed)))
    (tmp_path / "site").write_text(json.dumps(CAL))
    dynamic = task in DYNAMIC_TASKS
    geometry = dict(pad_offsets_by_width_m=TABLE) if dynamic else dict(tcp_offset_ee_m=OFFSET)
    (tmp_path / "episode").write_text(json.dumps(dict(task=task, ipc_directory="ipc",
        goal_world_m=GOAL, success_frames=1, **geometry)))
    model = NS(task=task, task_id=2 if source == "bc" else None, source=source,
               act=lambda obs: np.array([.1,.2,0,-.5 if dynamic else 1]))
    d = cli.Decisions(task, tmp_path / "episode", tmp_path / "site", None, preview=model)
    history, latest = StateHistory(d.pads), Latest(d.builder.targets)
    clock = DecisionClock(d, task_stream=True)
    start = time.monotonic_ns() - 10_000_000

    def tick(i, status, steps=0):
        stamp = start + i*1_000_000
        history.add(dict(state(stamp, width=.04 if dynamic else 0., session="reader"), status="ok", controller_session_id=SID,
                         controller_sequence=i, controller_status=status, task_steps=steps, task_start_sequence=2))
        latest.publish(replace(frame(i), acquisition_monotonic_ns=stamp), poses(task, i), 1)
        return clock.tick(latest.read(), history, time.monotonic_ns())

    tick(1, "disarmed")
    assert tick(2, "disarmed")["scheduler"] == "waiting_for_arm" and d.episode.steps == 0
    policy = tick(3, "armed")["policy"]
    assert policy["task"] == LAB_POLICY_IDS[task] and policy["action_valid"]
    assert not reader.fresh_task_decision(policy, policy["sample_ns"] + 200_000_001)
    d.episode.goal[:] = [0, 4.26, 2]
    reached = tick(4, "moving", 1)
    assert reached["episode"]["episode_success"] and reached["policy"]["action_valid"]
    assert reached["policy_ms"] >= 0
    cap = 11 if (dynamic or task == "button") and not fixed else None
    limit = cap or 200
    assert reached["policy"].get("stop_step") == cap
    assert "policy" in tick(5, "moving", limit - 1)
    assert "policy" not in tick(6, "moving", limit)
    final = tick(7, "disarmed", limit)
    assert final["episode"]["status"] == "horizon" and "policy" not in final
    assert final["episode"]["episode_success"] and final["episode"]["observed_steps"] == 3
    assert final["episode"]["final_success"] is (task == "button")
    initial = dict(session_id="reader", controller_state=dict(session_id=SID, sequence=3))
    snapshot = dict(initial, controller_state=dict(session_id=SID, sequence=4))
    results = deque()
    sent = []
    def publish(wire):
        req = decode(wire)
        sent.append(req)
        assert req.policy_task == LAB_POLICY_IDS[task]
        if dynamic:
            assert req.pad_calibration_id == d.pads.calibration_id and req.tcp_offset_ee_m is None
        else:
            assert req.tcp_offset_ee_m == tuple(OFFSET)
        if len(sent) == 2:
            results.append(encode(MotionResult(SID, 4, 10, "stopped", "task_step_limit")))
    rows = deque([policy, reached["policy"]])
    with patch.object(reader, "fresh_controller_snapshot", return_value=snapshot):
        if task == "push_cube":
            with pytest.raises(RuntimeError, match="no fresh SAC actions"):
                reader.send_task_actions(NS(is_shutdown=lambda: not rows), NS(publish=publish), [], deque(),
                                         results, None, initial, rows=iter(rows.popleft, None))
            assert not sent and not rows
            return
        result = reader.send_task_actions(NS(is_shutdown=lambda: False), NS(publish=publish), [], deque(),
                                          results, None, initial, rows=iter(rows))
    assert len(sent) == 2 and sent[0].action == (.1,.2,0,-.5 if dynamic else 1) and sent[1].finish is None
    assert sent[0].stop_step is None and sent[1].stop_step == cap
    assert result["task_success"] is None and result["episode_outcome"] == "horizon"


def test_reject_cross_task_offset_and_invalid_motion():
    from panda_deployment.action_adapter import ActionAdapter
    adapter = ActionAdapter.lab_task("push_cube", tcp_offset_ee_m=OFFSET)
    req = ActionPreview(SID, 2, "a"*32, [0,0,0,1], True, True, adapter.policy_task, OFFSET)
    controller = NS(session_id=SID, status="moving", command=None)
    for change in (dict(action=[0,0,0,-1]), dict(task=False), dict(finish="success", action=[0,0,0,1])):
        with pytest.raises(ValueError):
            replace(req, **change)
    for change in (dict(tcp_offset_ee_m=[0,0,0]), dict(policy_task=LAB_POLICY_IDS["button"])):
        reply, candidate = hc.submit_xyz_action(controller, adapter, replace(req, **change), [], 1, lambda: False)
        assert candidate is None and not reply["accepted"] and not reply["arm_submitted"]


def test_task_stream_requires_real_policy_and_one_authorization():
    decisions = Mock(pads=None)
    decisions.preview = NS(task="push_cube", source="mock")
    with pytest.raises(ValueError, match="live object policy"):
        DecisionClock(decisions, task_stream=True)
    decisions.preview.source = "bc"
    history = StateHistory(None)
    clock = DecisionClock(decisions, task_stream=True)
    history.add(dict(state(1), status="ok", controller_status="armed", controller_sequence=1))
    clock.session = history.active_session()
    history.add(dict(state(2), status="ok", controller_status="disarmed", controller_sequence=2))
    history.add(dict(state(3), status="ok", controller_status="armed", controller_sequence=3))
    record = clock.tick(None, history, 3)
    assert record["scheduler"] == "authorization_ended" and "policy" not in record
    decisions.observe.assert_not_called()


def test_explicit_live_entry_and_no_replay_or_mock(tmp_path, monkeypatch):
    weights = tmp_path / "policy.pt"
    weights.touch()
    args = ["--task", "window_close", "--checkpoint", str(weights), "--inference-only",
            "--live", "camera.yaml", "--episode", "episode.yaml", "--output", "outputs/new"]
    with patch.object(cli, "run_perception", return_value=0) as run:
        assert lab_task.main("policy", args) == 0
        assert run.call_args.kwargs["task_stream"]
    for flags in (["--live", "camera.yaml", "--mock-policy"], ["--replay", "frames", "--checkpoint", str(weights)],
                  ["--live", "camera.yaml", "--checkpoint", str(weights), "--sync-live"]):
        monkeypatch.setattr(cli.sys, "argv", ["lab_perception.py", "--task", "button", "--task-stream",
                                              "--episode", "episode.yaml", *flags])
        with pytest.raises(SystemExit) as exc:
            cli.main()
        assert exc.value.code == 2


@pytest.mark.parametrize("steps,outcome", [(12, "authorization_ended"), (200, "missing_final_observation")])
def test_disarmed_without_new_pose_never_scores_final(tmp_path, steps, outcome):

    decisions = session(tmp_path, "push_cube")
    decisions.preview = NS(task="push_cube", source="native_sac")
    clock = DecisionClock(decisions, task_stream=True)
    history = StateHistory(None)
    history.add(dict(state(1), status="ok", controller_status="armed", controller_sequence=2,
                     task_steps=0, task_start_sequence=1))
    clock.session = history.active_session()
    clock.start_sequence = 1
    history.add(dict(state(2), status="ok", controller_status="disarmed", controller_sequence=301,
                     task_steps=steps, task_start_sequence=1))
    record = clock.tick(None, history, 2)
    if steps == 200:
        assert decisions.episode.terminal is None and "policy" not in record
        record = clock.tick(None, history, 2_000_000_002)
    assert record["scheduler"] == outcome and "policy" not in record
    assert decisions.episode.metrics.report()["final_success"] is None
    assert not decisions.episode.metrics.report()["evaluation_complete"]


@pytest.mark.parametrize("source", ["bc", "native_sac"])
def test_reach_stream_fixed_tcp_and_sample_ttl(tmp_path, source):
    from panda_deployment.lab_tasks import CLOSED_OFFSET
    (tmp_path / "cal").write_text(json.dumps(CAL))
    ep = tmp_path / "reach"
    ep.write_text(json.dumps(dict(task="reach", goal_world_m=[0, .56, .1], ipc_directory="ipc")))
    model = NS(task="reach", task_id=None, source=source, act=lambda obs: np.array([0., .1, 0., 1.]))
    d = cli.Decisions("reach", ep, tmp_path / "cal", None, preview=model, task_stream=True)
    assert d.reader.tcp_offset_ee_m == CLOSED_OFFSET
    clock = DecisionClock(d, task_stream=True)
    history, latest = StateHistory(d.pads), Latest(d.builder.targets)
    start = time.monotonic_ns() - 10_000_000

    def tick(i, status, steps):
        stamp = start + i * 1_000_000
        history.add(dict(state(stamp), status="ok", controller_session_id=SID,
                         controller_sequence=i, controller_status=status,
                         task_start_sequence=1, task_steps=steps))
        latest.publish(replace(frame(i), acquisition_monotonic_ns=stamp), poses("reach", i), 1)
        return clock.tick(latest.read(), history, time.monotonic_ns())

    tick(1, "disarmed", 0)
    assert tick(2, "disarmed", 0)["scheduler"] == "waiting_for_arm"
    tick(3, "armed", 0)
    record = tick(4, "moving", 1)
    assert record["episode"]["episode_success"] and "preview" not in record
    policy = record["policy"]
    assert policy["task"] == LAB_POLICY_IDS["reach"] and policy["action"] == [0., .1, 0., 1.]
    stamp = policy["sample_ns"]
    assert reader.fresh_task_decision(policy, stamp + 200_000_000)
    assert not reader.fresh_task_decision(policy, stamp + 200_000_001)
    assert not reader.fresh_task_decision(policy, stamp - 1)
    assert not reader.fresh_task_decision(dict(policy, action_ready_monotonic_ns=stamp+299_000_000),
                                          stamp + 300_000_000)
    assert not reader.fresh_task_decision(dict(policy, sample_ns=None), stamp + 1)
    assert "policy" not in tick(5, "moving", 200)
    final = tick(6, "disarmed", 200)
    assert final["episode"]["final_success"] and "policy" not in final
