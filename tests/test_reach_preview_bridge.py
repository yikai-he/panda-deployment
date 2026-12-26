import io
import json
import socket
import sys
import time
from types import SimpleNamespace
from threading import Thread

import numpy as np
import pytest

from scripts import reach_preview_bridge as b
from panda_deployment.control_protocol import decode


def state():
    now = time.monotonic_ns()
    packet = dict(reader="b"*32, session="a"*32, sequence=4, state_ns=now, camera_ns=now,
                  action=[-.6,1,.75,1])
    snap = dict(session_id=packet["reader"], received_monotonic_ns=now, controller_state=dict(
        session_id=packet["session"], sequence=5, controller_status="disarmed", valid=True, fault_reason=None,
        measurement=dict(robot_mode="Idle", valid=True, gripper_width_m=0.)))
    return packet, snap


@pytest.mark.parametrize("change", [dict(sequence=6), dict(session="c"*32), dict(reader="d"*32),
                                    dict(camera_ns=0), dict(state_ns=0), dict(action=[0,0,0,-1])])
def test_bad_request(change):
    packet, snap = state()
    with pytest.raises(ValueError):
        b.request_for(dict(packet, **change), snap, time.monotonic_ns())


@pytest.mark.parametrize("accept", [True, False])
def test_bridge(monkeypatch, tmp_path, accept):
    sent = []
    end = SimpleNamespace(get_num_connections=lambda: 1)
    def subscribe(topic, cls, cb, **kw):
        assert topic == b.ACTION_PREVIEW_RESULT_TOPIC
        end.cb = cb
        return end

    def publish(wire):
        req = decode(wire)
        sent.append(req)
        assert not req.execute_xyz and not req.task and req.policy_task == b.LAB_REACH_TASK
        reply = dict(request_id=req.request_id, session_id=req.session_id, controller_session_id=req.session_id,
                     state_sequence=req.state_sequence, execution_disabled=True, preview_accepted=accept,
                     raw_action=req.action, policy_task=req.policy_task, candidate_robotiq_rpr=255,
                     training_target_clipped=False)
        end.cb(SimpleNamespace(data=json.dumps(reply)))

    def publisher(topic, cls, **kw):
        assert topic == b.ACTION_PREVIEW_TOPIC
        end.publish = publish
        return end
    monkeypatch.setitem(sys.modules, "rospy", SimpleNamespace(init_node=lambda *a, **k: None,
        is_shutdown=lambda: False, Publisher=publisher, Subscriber=subscribe))
    monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(String=str))
    monkeypatch.setattr(b, "fresh_controller_snapshot", lambda *a: state()[1])
    parent, child = socket.socketpair()
    thread = Thread(target=b.bridge, args=(child.detach(), tmp_path), daemon=True)
    thread.start()
    log = io.StringIO()
    with parent, parent.makefile("rwb") as stream:
        parent.settimeout(4)
        assert stream.readline() == b"ready\n"
        pkt, _ = state()
        row = dict(reader_session_id=pkt["reader"], controller_session_id=pkt["session"],
                   controller_sequence=4, robot_state_receive_monotonic_ns=pkt["state_ns"])
        result = dict(upright_action=np.array(pkt["action"]), goal_mm=np.zeros(3), cube_mm=np.zeros(3))
        if accept:
            assert b.submit(stream, log, row, result, 1, pkt["camera_ns"])[1] is False
        else:
            with pytest.raises(RuntimeError, match="Rejected"):
                b.submit(stream, log, row, result, 1, pkt["camera_ns"])
    thread.join(2)
    assert not thread.is_alive() and len(sent) == 1
    assert json.loads(log.getvalue())["reply"]["preview_accepted"] is accept


@pytest.mark.parametrize("change", [
    {"controller_status": "armed"}, {"valid": False}, {"fault_reason": "fault"},
    {"robot_mode": "Move"}, {"gripper_width_m": .01},
])
def test_reject_unsafe_snapshot(change):
    packet, snapshot = state()
    controller = snapshot["controller_state"]
    target = controller if change.keys() <= controller.keys() else controller["measurement"]
    target.update(change)
    with pytest.raises(ValueError):
        b.request_for(packet, snapshot, time.monotonic_ns())


@pytest.mark.parametrize("enabled", [False, True])
def test_review_cli_uses_only_upright_action_when_opted_in(tmp_path, monkeypatch, enabled):
    from contextlib import nullcontext
    from scripts import reach_live_review as review
    from panda_deployment.perception import lab_pipeline, realsense, sources

    local = tmp_path / "configs/local"
    cal = local / "L515-table-review-01"
    cal.mkdir(parents=True)
    (cal / "color_plane_candidate.yaml").write_text(json.dumps(dict(
        camera_frame=review.FRAME, reference="test-serial", T_base_camera=np.eye(4).tolist())))
    (local / "camera.yaml").write_text(json.dumps(dict(live=dict(
        camera=dict(frame_id=review.FRAME, serial="test-serial"), source=dict(no_frame_timeout_s=1)))))
    monkeypatch.setattr(review, "root", tmp_path)
    monkeypatch.setattr(sys, "argv", ["review", "--state-dir", str(tmp_path)] +
                        (["--controller-preview"] if enabled else []))
    monkeypatch.setattr(review, "LabPolicy", lambda *a, **k: object())
    monkeypatch.setattr(review, "Episode", lambda *a, **k: object())
    monkeypatch.setattr(realsense, "create_camera", lambda cam: None)
    ticks = iter(range(1, 23))
    clock = SimpleNamespace(time_ns=lambda: 1)
    def frames():
        for i in ticks:
            clock.monotonic_ns = lambda: i * 130_000_000
            yield SimpleNamespace(acquisition_monotonic_ns=clock.monotonic_ns(), stream_epoch=1,
                                  timestamp_ns=i, frame_number=i, frame_id=review.FRAME)
    monkeypatch.setattr(review, "time", clock)
    monkeypatch.setattr(sources, "LiveFrameSource", lambda *a, **k: nullcontext(frames()))
    def process(f):
        return dict(cube=SimpleNamespace(valid=True, status=SimpleNamespace(value="tracked"), object_id="cube",
                    frame_id=f.frame_id, timestamp_ns=f.timestamp_ns, source_frame_number=f.frame_number,
                    T_frame_object=np.eye(4)))
    monkeypatch.setattr(lab_pipeline.LabPipeline, "build", lambda *a: SimpleNamespace(process_frame=process))
    def sample(t):
        return dict(failure_code=None, controller_status="disarmed", gripper_opening_ratio=0,
                    reader_session_id="a"*32, controller_session_id="b"*32, controller_sequence=t,
                    robot_state_receive_monotonic_ns=t, state_perception_receive_skew_ms=0, robot_state_age_ms=0), None
    monkeypatch.setattr(review, "RosPolicyState", lambda *a: SimpleNamespace(sample=sample))
    upright = [0.2, 0.3, 0.4, 1.]
    result = dict(raw_action=np.array([-1., 0, 0, 1]), upright_action=np.array(upright),
                  cube_mm=np.zeros(3), goal_mm=np.zeros(3), tcp_mm=np.zeros(3), raw_delta_mm=np.zeros(3),
                  upright_delta_mm=np.zeros(3), raw_z_dot_up=-1, upright_z_dot_up=1,
                  raw_world_xyzw=[1,0,0,0], upright_world_xyzw=[0,0,0,1])
    monkeypatch.setattr(review, "compare", lambda *a: (None, result))
    def channel(path):
        assert enabled
        return nullcontext(None)
    def exchange(stream, packet):
        assert packet["action"] == upright
        return dict(session_id=packet["session"], controller_session_id=packet["session"],
                    state_sequence=packet["sequence"], execution_disabled=True, preview_accepted=True,
                    raw_action=packet["action"], policy_task=b.LAB_REACH_TASK, candidate_robotiq_rpr=255,
                    training_target_clipped=False)
    monkeypatch.setattr(b, "ros_channel", channel)
    monkeypatch.setattr(b, "exchange", exchange)
    review.main()
    out = tmp_path / "outputs/reach_diagnostic_1"
    report = json.loads((out / "review.json").read_text())
    assert report["samples"] == 20 and report["execution_disabled"] and not report["calibration_verified"]
    assert (out / "receipts.jsonl").exists() == enabled
    if enabled:
        assert report["previews_accepted"] == len((out / "receipts.jsonl").read_text().splitlines()) == 20
