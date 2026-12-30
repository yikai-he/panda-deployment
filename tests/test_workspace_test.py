from dataclasses import replace
import time

import pytest

from maintenance import panda_workspace_test as ws
from panda_deployment.control_protocol import RobotMeasurement, RobotState


def measured(pos):
    return RobotMeasurement(time.time_ns(), pos, ws.XYZW, [0]*7, [0]*7, [0]*6, .08, robot_mode="Idle")


@pytest.mark.parametrize("face,axis,end", [
    ("front", 0, .715), ("back", 0, .255), ("left", 1, .142),
    ("right", 1, -.218), ("up", 2, .35486837), ("down", 2, .03486837)])
def test_round_trip(face, axis, end):
    probe = ws.Probe(face)
    assert probe.point(99)[axis] == pytest.approx(end)
    assert probe.point(199) == pytest.approx(probe.home)
    pos = list(ws.HOME)
    for i in range(len(probe)):
        x, y, z, grip = probe.action(i, measured(pos))
        assert grip == 1
        pos = [p + d*.020 for p,d in zip(pos,(y,-x,z))]
        assert ws.Limits.lab_reach().contains(pos)
        assert probe.tcp(pos, ws.XYZW) == pytest.approx(probe.point(i))
    assert probe.closest == pytest.approx(.020)
    assert probe.hits == 10
    final = measured(pos)
    state = RobotState("a"*32, 1, final.timestamp_ns, "disarmed", True, final)
    assert probe.verify_return(state, state.session_id)["home_error_mm"] < 1
    with pytest.raises(RuntimeError):
        probe.verify_return(state, "b"*32)
    with pytest.raises(RuntimeError):
        probe.verify_return(replace(state, measurement=replace(final, ee_position_base_m=(.439,-.038,.149))), state.session_id)


def test_preview_only_and_limits(monkeypatch):
    monkeypatch.setattr(ws.motion, "execute", lambda _: pytest.fail("unexpected motion"))
    assert ws.main([]) == 0
    assert ws.main(["front", "--distance-mm", "10"]) == 0
    for value in ("0", "41"):
        assert ws.main(["down", "--distance-mm", value, "--execute"]) == 2
    with pytest.raises(SystemExit):
        ws.main(["--execute"])
    with pytest.raises(RuntimeError):
        ws.Probe("front").action(99, measured((.721,-.038,.149)))
    with pytest.raises(RuntimeError, match="连续"):
        ws.Probe("front").action(100, measured((.709,-.038,.149)))
