"""Synthetic Hammer calibration, live arm gating and ROS task payloads."""
from collections import deque
from dataclasses import replace
import json
import time
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np
import pytest

from panda_deployment.control_protocol import MotionResult, decode, encode
from panda_deployment.lab_async import DecisionClock, Latest, StateHistory
from panda_deployment.lab_episode import PadCalibration
from panda_deployment.lab_tasks import HAMMER_POLICY
from scripts import lab_task, panda_hardware_controller as hc, ros_state_reader as reader

from helpers.perception import frame, poses, state, CAL, GOAL, T
from scripts import lab_perception as cli

TABLE = [[0,0,0,-.08], [.04,0,0,-.07], [.08,0,0,-.06]]
SID = "a"*32


def test_hammer_limits_and_calibration(rig, capsys):
    data = json.loads(rig.site.read_text())
    data.update(lab_task="hammer", pad_offsets_by_width_m=TABLE,
                workspace_min_base_m=[.2,-.5,.1], measured_ee_speed_limit_m_s=.01,
                tcp_workspace_min_base_m=[.2,-.5,.02], tcp_workspace_max_base_m=[.8,.5,.5],
                robotiq_max_speed=20, robotiq_max_force=5)
    rig.site.write_text(json.dumps(data))
    assert lab_task.main("controller", ["--task","hammer","--limits",str(rig.site)]) == 0
    check = json.loads(capsys.readouterr().out)
    assert check["execution_disabled"] and check["pad_calibration_id"] == PadCalibration(TABLE).calibration_id
    episode = rig.site.with_name("episode.yaml")
    args = ["--task", "hammer","--limits",str(rig.site),"--episode",str(episode)]
    episode.write_text(json.dumps(dict(task="hammer", pad_offsets_by_width_m=TABLE)))
    assert lab_task.main("controller", args) == 0
    episode.write_text(json.dumps(dict(task="hammer", pad_offsets_by_width_m=TABLE[::2])))
    with pytest.raises(SystemExit):
        lab_task.main("controller", args)
    _, limits = hc.load_lab_controller("hammer", rig.site)
    with pytest.raises(RuntimeError, match="TCP"):
        limits.check_tcp([.4,0,.57], [0,0,0,1], "target")
    for change in (dict(tcp_offset_ee_m=[0,0,-.07]), dict(robotiq_max_force=None),
                   dict(robotiq_max_speed=256), dict(pad_offsets_by_width_m=TABLE[1:]),
                   dict(pad_offsets_by_width_m=TABLE[:2]), dict(lab_task="button"),
                   dict(tcp_workspace_min_base_m=[.2,-.5,.1])):
        rig.site.write_text(json.dumps(dict(data, **change)))
        with pytest.raises((ValueError, RuntimeError)):
            hc.load_lab_controller("hammer", rig.site)


@pytest.mark.parametrize("source", ["native_sac", "bc"])
def test_hammer_live_decision_to_ros(source, tmp_path):
    (tmp_path/"site").write_text(json.dumps(CAL))
    (tmp_path/"episode").write_text(json.dumps(dict(task="hammer", ipc_directory="ipc",
        goal_world_m=GOAL, pad_offsets_by_width_m=TABLE)))
    model = NS(task="hammer", source=source, task_id=None if source == "native_sac" else 1,
               act=lambda obs: np.array([0,.2,0,-.5]))
    decisions = cli.Decisions("hammer", tmp_path/"episode", tmp_path/"site", None, preview=model)
    with pytest.raises(ValueError, match="calibrated"):
        DecisionClock(decisions, task_stream=True)
    decisions = cli.Decisions("hammer", tmp_path/"episode", tmp_path/"site", None, preview=model,
                              nail=NS(camera="camera", zero=T()))
    clock = DecisionClock(decisions, task_stream=True)
    history, latest = StateHistory(decisions.pads), Latest(decisions.builder.targets)
    now = time.monotonic_ns()
    for i in [1,2]:
        stamp = now - (3-i)*1_000_000
        history.add(dict(state(stamp, width=.08, session="reader"), status="ok", controller_session_id=SID,
                         controller_sequence=i, controller_status="armed", task_steps=0, task_start_sequence=0))
        latest.publish(replace(frame(i), acquisition_monotonic_ns=stamp), poses("hammer",i), 1)
    result = clock.tick(latest.read(), history, now)
    assert result["observation"][3] == pytest.approx(.08/.085)
    policy = result["policy"]
    assert policy["pad_calibration_id"] == decisions.pads.calibration_id and policy["tcp_offset_ee_m"] is None
    initial = dict(session_id="reader", controller_state=dict(session_id=SID, sequence=2))
    results = deque()
    def publish(wire):
        req = decode(wire)
        assert req.policy_task == HAMMER_POLICY and req.action[3] == -.5
        from panda_deployment.action_adapter import ActionAdapter
        adapter = ActionAdapter.lab_task("hammer", pad_offsets_by_width_m=TABLE)
        assert adapter.matches_geometry(req)
        wrong = replace(req, pad_calibration_id="0"*64)
        reply, candidate = hc.submit_xyz_action(NS(session_id=SID, status="moving"), adapter, wrong, [], 0, lambda: False)
        assert candidate is None and reply["rejection_reason"] == "policy_tcp_or_action_mismatch"
        results.append(encode(MotionResult(SID,2,10,"stopped","task_step_limit")))
    with patch.object(reader, "fresh_controller_snapshot", return_value=initial):
        outcome = reader.send_task_actions(NS(is_shutdown=lambda: False), NS(publish=publish), [], deque(),
                                           results, None, None, initial, rows=iter([policy]))
    assert outcome["episode_outcome"] == "horizon"
