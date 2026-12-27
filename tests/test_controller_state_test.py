import json
import math
import subprocess
import sys

import pytest

from helpers.cartesian import frame
from scripts.controller_state_test import inspect_states, ROOT


def data(yaw=0., change=None):
    rows = []
    q = [-.07, .003, -.017, -2.61, 0., 2.61, .699-yaw]
    for i in range(101):
        r = vars(frame(i, yaw, q=q, q_d=q, dq_d=[0.]*7, last_motion_errors=[]))
        r.update(time=i, robot_mode="Idle", O_T_EE_d=r["O_T_EE"][:])
        if i == 17 and change:
            r.update(change)
        rows.append(json.dumps(r))
    return "\n".join(rows).encode()


@pytest.mark.parametrize("yaw", [0., math.pi/2])
def test_controller_only_reads(yaw):
    out = inspect_states("button", data(yaw))
    assert out["controller_samples"] == 6 and out["controller_status"] == "disarmed"
    assert out["execution_disabled"] and not out["motion_authorized"]
    assert out["task_home"] == bool(yaw)
    assert out["preview_j7_delta_deg"] == (None if yaw else -90.)


@pytest.mark.parametrize("change", [
    {"robot_mode": "Reflex"}, {"joint_collision": [1]*7},
    {"O_T_EE_d": [0]*16}, {"dq_d": [.01]*7}, {"current_errors": ["fault"]},
    {"time": 16}, {"cartesian_contact": [1]*6},
])
def test_reject_fault_between_controller_samples(change):
    with pytest.raises(ValueError):
        inspect_states("button", data(change=change))


@pytest.mark.parametrize("args", [["controller", "--state-only", "--start"],
                                   ["controller", "--confirm-fci-and-collision-settings"], ["run"]])
def test_no_live_fallback(args):
    p = subprocess.run([ROOT/"scripts/lab", "button", *args], capture_output=True)
    assert p.returncode == 2 and b"quarantined" in p.stderr


def test_button_replay_without_numpy_typing(tmp_path):
    recording = tmp_path / "input.jsonl"
    recording.write_bytes(data())
    code = """
import numpy
import runpy
import sys
sys.modules['numpy.typing'] = None
sys.argv = sys.argv[1:]
runpy.run_path(sys.argv[0], run_name="__main__")
"""
    result = subprocess.run(
        [sys.executable, "-B", "-c", code, ROOT / "scripts/controller_state_test.py",
         "button", "--replay", recording],
        capture_output=True, text=True, check=True,
    )
    report = json.loads(result.stdout)
    assert report["controller_status"] == "disarmed"
    assert report["execution_disabled"] and report["preview_j7_delta_deg"] == -90.


@pytest.mark.parametrize("deg,action,delta", [(90, "none", None), (87, "home", None), (30, "wrist", -60)])
def test_startup_preview_matches_controller(deg, action, delta):
    result = inspect_states("button", data(math.radians(deg)))
    assert result["home_action"] == action
    assert result["preview_j7_delta_deg"] == pytest.approx(delta)
    assert result["execution_disabled"] and not result["motion_authorized"]


@pytest.mark.parametrize("gap,bad", [(True, False), (False, True), (True, True)])
def test_capture_diagnostics_distinguish_timing_and_transforms(gap, bad):
    rows = [json.loads(line) for line in data().splitlines()]
    if gap:
        for row in rows[64:]:
            row["time"] += 3
    if bad:
        rows[17]["O_T_EE_c"][15] = 0
    with pytest.raises(ValueError) as fault:
        inspect_states("button", b"\n".join(json.dumps(r).encode() for r in rows))
    message = str(fault.value)
    assert ("span_ms=103 expected=100 gaps_after_index_ms=[(63, 4)]" in message) == gap
    assert ("invalid_bottom_rows={'O_T_EE_c': 1}" in message) == bad
