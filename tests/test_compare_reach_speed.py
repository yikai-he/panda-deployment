"""Synthetic motion logs only."""
import gzip
import json
import sys

import pytest

from tools import compare_reach_speed as compare
from maintenance.panda_motion_test import PROFILES, SpeedTest


def log(path, session, fault=None):
    rows = []
    def add(kind, **fields):
        rows.append(dict(event=kind, time_ns=t, monotonic_ns=t, data=fields))
    offsets = [x for x,n in PROFILES[64] for _ in range(n)]
    for i,offset in enumerate(offsets):
        t = i*125_000_000
        add("reference",step=i+1,base_x_offset_mm=offset)
        ids = dict(session_id=session,request_id=str(i),state_sequence=i)
        add("request",**ids,policy_task="panda-reach-lab-v3",action=[0,.5,0,-1])
        add("receipt",**ids,accepted=True,arm_submitted=True,command_sequence=i,
            measured_to_commanded_ee_m=.0005,policy_hz=8,task_steps_remaining=63-i,
            target_rate_limited=False,requested_xyz_m=[0,.01,0],submission_tcp_world_m=[0,.595,0],
            observation_tcp_world_m=[0,.595,0])
        t += 25_000_000
        vx = -.004 if 17<=i<47 else .005
        add("state",timestamp_ns=t,valid=True,session_id=session,cartesian_velocity_base=[vx,0,0,0,0,0],
            ee_position_base_m=[.435,0,0],ee_quaternion_base_xyzw=[0,0,0,1])
    t+=1
    add("result",session_id=session,status="stopped",reason="task_step_limit",command_sequence=63)
    if fault=="stop":
        rows[-1]["data"]["reason"]="stop_requested"
    if fault=="scale":
        rows[2]["data"]["requested_xyz_m"][1]=.05
    if fault=="short":
        rows.pop()
    with (gzip.open if path.suffix==".gz" else open)(path,"wt") as f:
        for r in rows:
            print(json.dumps(r),file=f)
    return path


def test_comparison(tmp_path,monkeypatch,capsys):
    a=log(tmp_path/"a.gz","a")
    b=log(tmp_path/"b.jsonl","b")
    monkeypatch.setattr(sys,"argv",["compare",str(a),str(b)])
    compare.main()
    out=capsys.readouterr().out
    assert "8.000\t8.000\t0.000" in out
    assert "25.000\t25.000\t0.000" in out
    log(b,"a")
    with pytest.raises(SystemExit):
        compare.main()


@pytest.mark.parametrize("fault",["stop","short","scale"])
def test_invalid_trial(tmp_path,fault):
    with pytest.raises(ValueError):
        compare.metrics(log(tmp_path/"bad.jsonl","a",fault))

def test_log_uses_recorded_pad_offset(tmp_path):
    path = log(tmp_path/"pad.jsonl", "pad")
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    probe = SpeedTest(64)
    for row in rows:
        data = row["data"]
        if row["event"] == "request":
            data["action"][3] = 1
        if row["event"] == "reference":
            data.update(probe.reference(data["step"] - 1))
        if row["event"] == "state":
            # 90 degree pitch: the local Z offset is projected onto base X.
            data["ee_quaternion_base_xyzw"] = [0, 2**-.5, 0, 2**-.5]
            data["ee_position_base_m"][0] += .07413163
    path.write_text("".join(json.dumps(r)+"\n" for r in rows))
    _, _, values = compare.metrics(path)
    assert values["中段负 X 速度中位数 mm/s"] == pytest.approx(4.)
