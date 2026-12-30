"""Simulated ROS transport, local datagram receiver and a fake clock only."""
import io
import json
import socket
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, Mock

import pytest

from maintenance import panda_motion_test as tool
from panda_deployment.control_protocol import RobotMeasurement

from helpers.hardware import Clock, FakeRos


def test_preview_and_local_stop(tmp_path, monkeypatch):
    path = tmp_path / "fake.sock"
    monkeypatch.setattr(tool.ipc, "XYZ_SOCKET", path)
    channel = Mock()
    factory = Mock(return_value=MagicMock())
    factory.return_value.__enter__.return_value = channel
    monkeypatch.setattr(socket, "socket", factory)
    assert tool.main([]) == 0
    for steps in ("64", "200"):
        assert tool.main(["--speed-test", steps]) == 0
    factory.assert_not_called()
    assert tool.main(["--stop"]) == 0
    channel.sendto.assert_called_once_with(b"stop", str(path))
    channel.sendto.side_effect = FileNotFoundError()
    assert tool.main(["--stop"]) == 2


@pytest.mark.parametrize("axis,first", [("x",[0,.1,0]), ("y",[-.1,0,0]), ("z",[0,0,.1])])
def test_pattern(axis, first):
    seq = tool.pattern(axis, False)
    assert seq[:3] == [first+[1]]*3
    assert seq[3:6] == [[-x for x in first]+[1]]*3
    assert seq[6:] == tool.pattern(axis, True) == [[0,0,0,1]]*2


@pytest.mark.parametrize("case", ["normal","zero","64","200","probe","stalled","enter","disconnect","rejected","before_motion","wrong_steps","no_reply","fault"])
def test_stream(monkeypatch, case):
    clock, ros, log = Clock(), FakeRos(), io.StringIO()
    monkeypatch.setattr(tool, "time", clock)
    actions = tool.SpeedTest(int(case)) if case.isdigit() else tool.pattern("x", case == "zero")
    if case in ("probe", "stalled"):
        from maintenance.panda_workspace_test import Probe
        actions = Probe("front")
    sid = "a"*32
    seq = 0
    sent = []
    def result(status, reason):
        wire = tool.encode(tool.MotionResult(sid,sent[-1][1],clock.time_ns(),status,reason))
        ros.subscribers[tool.HARDWARE_RESULT_TOPIC](NS(data=wire))
    stop = Mock(side_effect=lambda: result("stopped","stop_requested"))
    monkeypatch.setattr(tool,"request_stop",stop)
    def tick(seconds):
        nonlocal seq
        clock.ns += round(seconds*1e9)
        seq += 1
        status = "disarmed" if seq == 1 else "moving" if sent else "armed"
        x = actions.point(len(sent)-1)[0] if case == "probe" and sent else .435
        m = RobotMeasurement(clock.time_ns(),[x,-.038,.149],[0,0,0,1],[0]*7,[0]*7,[0]*6,.08,robot_mode="Idle")
        wire = tool.encode(tool.RobotState(sid,seq,clock.time_ns(),status,True,m))
        ros.subscribers[tool.HARDWARE_STATE_TOPIC](NS(data=wire))
    clock.sleep = tick
    ros.get_master = lambda: NS(getSystemState=lambda: (1, "", [[], [], []]))
    for topic in (tool.HARDWARE_STATE_TOPIC, tool.ACTION_PREVIEW_RESULT_TOPIC, tool.HARDWARE_RESULT_TOPIC):
        ros.Publisher(topic,str,1)
    def receive(msg):
        req = tool.decode(msg.data)
        assert req.policy_task == tool.LAB_REACH_TASK
        if case in ("probe", "stalled"):
            assert req.action[0] == 0 and req.action[3] == 1
        elif case.isdigit():
            assert req.action == pytest.approx((0, actions.offsets[len(sent)]/20, 0, 1))
        else:
            assert req.action == tuple(actions[len(sent)])
        sent.append((clock.ns,req.state_sequence))
        if case == "disconnect":
            ros.publishers.remove(tool.HARDWARE_STATE_TOPIC)
        if case == "no_reply":
            return
        reply = dict(session_id=sid, state_sequence=req.state_sequence, request_id=req.request_id, xyz_receipt=True,
                     measured_to_commanded_ee_m=.0001, accepted=case != "rejected", task_steps_remaining=0 if case == "wrong_steps" else len(actions)-len(sent))
        if case == "before_motion":
            reply.update(accepted=False, arm_submitted=False, rejected_before_motion=True,
                         final_controller_state="fault", rejection_reason="lab_reach_not_stationary")
        ros.subscribers[tool.ACTION_PREVIEW_RESULT_TOPIC](NS(data=json.dumps(reply)))
        if case == "fault":
            result("failed","controlled_stop_failed")
        elif len(sent) == len(actions):
            result("stopped","task_step_limit")
    ros.Subscriber(tool.ACTION_PREVIEW_TOPIC,str,receive,1)
    def run():
        return tool.stream(ros,str,actions,log,lambda: case=="enter" and bool(sent))
    if case == "before_motion":
        assert run() == 2 and len(sent) == 1
        stop.assert_not_called()
        return
    if case in ("normal","zero","64","200","probe"):
        assert run() == 0
        assert len(sent)==len(actions)
        assert all(b-a >= 125_000_000 for (a,_),(b,_) in zip(sent,sent[1:]))
        assert json.loads(log.getvalue().splitlines()[-1])["event"] == "result"
        stop.assert_not_called()
    else:
        with pytest.raises(KeyboardInterrupt if case == "enter" else RuntimeError):
            run()
        assert len(sent) == (3 if case == "stalled" else 1)
        assert stop.call_count == int(case != "fault")


@pytest.mark.parametrize("steps", [2, 8, 64, 200])
def test_motion_test_authorization_fixed_registers(monkeypatch, steps):
    from scripts import panda_hardware_controller as hc

    channel = MagicMock()
    monkeypatch.setattr(hc.ipc, "private_directory", Mock())
    monkeypatch.setattr(hc.ipc, "socket", channel)
    assert hc.main(["xyz-access", "--authorize-motion-test", str(steps)]) == 0
    send = channel.socket.return_value.__enter__.return_value.sendto
    send.assert_called_once()
    data, path = send.call_args[0]
    assert path == str(hc.ipc.XYZ_SOCKET)
    assert list(map(int, data.split()[1:])) == [steps, 255, 5]
    send.reset_mock()
    assert hc.main(["xyz-access", "--authorize-task", str(steps), "20", "7"]) == 0
    assert list(map(int, send.call_args[0][0].split()[1:])) == [steps, 20, 7]


@pytest.mark.parametrize("args", [["3"], ["2", "10", "9"], ["2", "--stop"]])
def test_motion_test_authorization_rejects_invalid_args(monkeypatch, args):
    from scripts import panda_hardware_controller as hc

    channel = MagicMock()
    monkeypatch.setattr(hc.ipc, "socket", channel)
    with pytest.raises(SystemExit) as exc:
        hc.main(["xyz-access", "--authorize-motion-test", *args])
    assert exc.value.code == 2
    channel.socket.assert_not_called()


@pytest.mark.parametrize("steps", [64, 200])
def test_feedback_via_deployed_adapter(steps):
    profile = tool.SpeedTest(steps)
    assert len(profile) == steps
    def measured(x, y=-.038, z=.149):
        return RobotMeasurement(10**18, [x, y, z], [0,0,0,1], [0]*7, [0]*7, [0]*6, .08, robot_mode="Idle")
    assert profile.action(0, measured(.435)) == [0,0,0,1]
    assert profile.action(2, measured(.440)) == pytest.approx([0,.25,0,1])
    i = profile.offsets.index(-10)
    m = measured(.445, -.037, .148)
    action = profile.action(i, m)
    assert action == pytest.approx([.05,-1,.05,1])
    candidate = profile.adapter.preview(action, measurement=m, commanded_orientation=(0,0,0,1))
    assert candidate.candidate_ee_target_base_m == pytest.approx((.425,-.038,.149))
    assert not candidate.training_target_clipped
    assert profile.action(i, measured(.447))[1] == -1
    assert profile.action(steps-1, measured(.430)) == pytest.approx([0,.25,0,1])


def test_analyze(tmp_path, capsys):
    path = tmp_path / "test.jsonl"
    def receipt(x):
        return dict(accepted=True, requested_xyz_m=[0,.020,0], commanded_tcp_world_m=[0,x,0],
                    submission_tcp_world_m=[0,x/2,0], measured_to_commanded_ee_m=.0005)
    events = [("reference", dict(base_x_offset_mm=10)), ("reference", dict(base_x_offset_mm=0)),
              ("state", dict(cartesian_velocity_base=[.1,0,0])), ("request", {}), ("receipt", receipt(0)),
              ("state", dict(cartesian_velocity_base=[.003,.004,0,1,1,1])), ("request", {}),
              ("receipt", receipt(.001)), ("result", dict(status="stopped", reason="task_step_limit"))]
    path.write_text("".join(json.dumps(dict(time_ns=i*50_000_000, event=e, data=d))+"\n"
                            for i,(e,d) in enumerate(events)))
    assert tool.main(["--analyze", str(path)]) == 0
    out = capsys.readouterr().out
    for expected in ("峰值 5.000", "6.67 Hz", "请求 20.000", "指令位移 1.000", "实测位移 0.500", "平均 X 速度 +3.33", "task_step_limit"):
        assert expected in out
