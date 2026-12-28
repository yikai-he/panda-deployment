#!/usr/bin/env python3
"""Offline comparison of complete lab-v3 64-step speed tests. Python 3.8 + NumPy."""
import argparse
import gzip
import json
from pathlib import Path

import numpy as np


def require(ok, message):
    if not ok:
        raise ValueError(message)


def metrics(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", encoding="utf-8") as stream:
        rows = [json.loads(line) for line in stream if line.strip()]
    req, rec, ref, result = [[r for r in rows if r["event"] == kind]
                             for kind in ("request", "receipt", "reference", "result")]
    require(len(req) == len(rec) == len(ref) == 64 and len(result) == 1, "需要完整的 64 步日志")
    end = result[0]["data"]
    require(end["status"] == "stopped" and end["reason"] == "task_step_limit"
            and end["command_sequence"] == rec[-1]["data"]["command_sequence"], "未正常完成末步")
    # Historical trials used fixed-open. Never mix modes within a run.
    gripper = req[0]["data"]["action"][3]
    require(gripper in (-1, 1), "夹爪动作无效")
    offsets = [0]*2 + [10]*15 + [-10]*30 + [0]*17
    require(len({r["data"]["request_id"] for r in req}) == 64, "请求 ID 重复")
    for i, (request, receipt, reference) in enumerate(zip(req, rec, ref)):
        a, b, goal = request["data"], receipt["data"], reference["data"]
        require(goal["step"] == i+1 and goal["base_x_offset_mm"] == offsets[i]
                and a["session_id"] == b["session_id"] == end["session_id"]
                and a["request_id"] == b["request_id"] and a["state_sequence"] == b["state_sequence"]
                and request["monotonic_ns"] <= receipt["monotonic_ns"]
                and a["policy_task"] == "panda-reach-lab-v3" and b["policy_hz"] == 8
                and b["accepted"] and b["arm_submitted"] and b["task_steps_remaining"] == 63-i
                and not b["target_rate_limited"] and a["action"][3] == gripper
                and np.allclose(np.array(a["action"][:3])*.02, b["requested_xyz_m"], rtol=0, atol=1e-8),
                f"第 {i+1} 步不匹配")
    start = req[0]["monotonic_ns"]
    states = [r["data"] for r in rows if r["event"] == "state"
              and start < r["monotonic_ns"] < result[0]["monotonic_ns"]]
    require(len(states) > 1 and all(s["valid"] and s["session_id"] == end["session_id"] for s in states),
            "缺少有效的同会话运动状态")
    t = np.array([s["timestamp_ns"] for s in states], dtype=np.int64)
    rt = np.array([r["time_ns"] for r in rec], dtype=np.int64)
    dt = np.diff([r["monotonic_ns"] for r in rec])/1e6
    require(np.all(np.diff(t)>0) and np.all(np.diff(rt)>0) and np.all(dt>0), "时间戳未递增")
    v = np.array([s["cartesian_velocity_base"][:3] for s in states])*1000
    speeds = np.linalg.norm(v, axis=1)
    # Logs predating the pad-midpoint migration had a fixed MA model offset.
    offset = ref[0]["data"].get("tcp_offset_ee_m")
    require(all(r["data"].get("tcp_offset_ee_m") == offset for r in ref), "TCP 偏移不一致")
    if offset is None:
        offset = [0, 0, -0.0792245]
    require(len(offset) == 3 and offset[:2] == [0, 0], "仅支持轴向 TCP 偏移")
    x,y,z,w = np.array([s["ee_quaternion_base_xyzw"] for s in states]).T
    tcp = np.array([s["ee_position_base_m"][0] for s in states]) + 2*offset[2]*(x*z+w*y)
    origin = rec[0]["data"]["observation_tcp_world_m"][1]-.16
    middle = (t >= rt[17]) & (t < rt[47]) & (np.abs(tcp-origin) <= .005)
    tracking = np.array([r["data"]["measured_to_commanded_ee_m"] for r in rec])*1000
    require(np.isfinite(speeds).all() and np.isfinite(tcp).all() and np.isfinite(tracking).all(),
            "速度、位置或跟踪误差含无效值")
    values = {
        "回执频率 Hz": 1000/dt.mean(),
        "最大回执间隔 ms": dt.max(),
        "最大状态采样间隔 ms": np.diff(t).max()/1e6,
        "EE 平均合速 mm/s": speeds.mean(),
        "EE 峰值合速 mm/s": speeds.max(),
        "中段负 X 速度中位数 mm/s": np.median(-v[middle,0]) if middle.sum()>=3 else None,
        "最大 EE 跟踪误差 mm": tracking.max(),
    }
    for i, sign in ((17,-1),(47,1)):
        mask = (t>=rt[i]) & (t<rt[47] if i==17 else t<=t[-1])
        hit = np.flatnonzero(mask & (v[:,0]*sign>=3))
        label = f"第 {i+1} 步"
        values[label+" 达到反向 3 mm/s 用时 ms"] = (t[hit[0]]-rt[i])/1e6 if hit.size else None
        base = rec[i]["data"]["submission_tcp_world_m"][1]-.16
        values[label+" TCP 前冲 mm"] = max(0.,np.max((base-tcp[mask])*sign)*1000) if mask.any() else None
    return end["session_id"], req[0]["data"]["request_id"], values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline",type=Path)
    parser.add_argument("trial",type=Path,nargs="?")
    args = parser.parse_args()
    try:
        a = metrics(args.baseline)
        b = metrics(args.trial) if args.trial else None
        require(not b or a[:2]!=b[:2],"两份日志来自同一次测试")
    except (OSError, EOFError, ValueError, KeyError, TypeError, IndexError) as exc:
        parser.error(str(exc))
    print("指标\t基线 A" + ("\t实验 B\tB−A" if b else ""))
    for name,value in a[2].items():
        fields = [value]
        if b:
            other = b[2][name]
            fields += [other, None if other is None or value is None else other-value]
        print(name, *["缺数据或未达到" if x is None else f"{x:.3f}" for x in fields], sep="\t")


if __name__ == "__main__":
    main()
