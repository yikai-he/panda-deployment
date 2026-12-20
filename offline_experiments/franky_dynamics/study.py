"""Fixed-trace translation probes. No hardware commands, no new policy calls."""
import argparse
import csv
import gzip
import json
from pathlib import Path
import subprocess

import numpy as np

from offline_experiments.policy_supervision.replay import BASE, L, NAMES, shadow

HERE = Path(__file__).resolve().parent
OLD = HERE.parent / "policy_supervision/results/study01"
CONFIG = json.loads((OLD / "config.json").read_text())
AXIS = np.array([0.68, 1.6, 416.0])
BUDGET = np.array([BASE["approved_dynamics"][k] for k in
                   ("max_speed_m_s", "max_acceleration_m_s2", "max_jerk_m_s3")])
PROFILES = {"custom": BUDGET / np.sqrt(3), "default": AXIS}


def mm(x):
    return np.linalg.norm(x, axis=-1) * 1000


def base(p):
    return np.stack((p[..., 1] - .16, -p[..., 0], p[..., 2] + .099), axis=-1)


def write(path, rows):
    with path.open("x") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def prior(task, name):
    with gzip.open(OLD / "metrics" / f"{task}_{name}.csv.gz", "rt") as f:
        for record in csv.DictReader(f):
            yield record


def inputs(task):
    ticks = list(prior(task, "timestep_metrics"))
    stops = [r for r in prior(task, "rejection_cases") if r["bias"] == "0"]
    events = {(int(r["row"]), r["scope"]): r for r in stops}
    def column(key):
        return np.array([float(r[key]) for r in ticks]).reshape(100, 200)
    assert np.all(column("row") == np.arange(100)[:, None])
    assert np.all(column("step") == np.arange(1, 201))
    def xyz(prefix):
        return np.stack([column(prefix + k) for k in "xyz"], axis=-1)
    data = []
    for i in range(100):
        with np.load(OLD / "trajectories" / task / f"{i//20}-{i:03}.npz") as d:
            data.append({k: d[k].astype(float) for k in ("tcp","goal","action","before","after","next")})
    d = {k: np.stack([row[k] for row in data]) for k in data[0]}
    d.update(M=xyz("M"), T=xyz("T"), sim=xyz("sim"), rate=column("rate_clip"),
             actual=column("actual_mm"), events=events)
    np.testing.assert_allclose(base(d["tcp"]), d["M"], atol=1e-10)
    np.testing.assert_allclose(base(d["after"]), d["sim"], atol=1e-10)
    origin = d["tcp"] if task == "reach" else d["before"]
    d["requested"] = origin + CONFIG[task]["scale"] * d["action"][:, :, :3]
    d["request_mm"] = mm(d["requested"] - origin)
    np.testing.assert_allclose(d["request_mm"], column("raw_mm"), atol=2e-5)
    return d


def plan(exe, start, targets, limits, period, stride):
    """Sample each synchronized plan, carrying its end state into the next request."""
    count, steps, _ = targets.shape
    lines = []
    for m, t in zip(start, targets):
        lines.append(" ".join(map(str, [steps, period, stride, *limits, *m, *t.ravel()])))
    result = subprocess.run([str(exe)], input="\n".join(lines), text=True, capture_output=True)
    if result.returncode:
        raise RuntimeError(result.stderr)
    out = np.fromstring(result.stdout, sep=" ").reshape(count, steps, period // stride, 10)
    assert np.isfinite(out).all()
    assert np.max(abs(out[..., 4:7])) <= limits[0] + 1e-7
    assert np.max(abs(out[..., 7:])) <= limits[1] + 1e-7
    return out


def fields(prefix, vector):
    return {f"{prefix}_{axis}": value for axis, value in zip("xyzg", vector)}


def reach(exe, out):
    d = inputs("reach")
    start = d["M"][:, 0]
    target = d["T"][:, :1]
    np.testing.assert_allclose(base(d["requested"][:, :1]), target, atol=1e-7)
    plans = {k: plan(exe, start, target, limits, 125, 1)[:, 0] for k, limits in PROFILES.items()}
    rows = []
    for i, initial in enumerate(start):
        box = d["events"][i, "box"]
        geo = d["events"][i, "geometry"]
        row = dict(row=i, seed=i//20, **fields("tcp_world",d["tcp"][i,0]),
                   **fields("goal_world",d["goal"][i,0]), **fields("action",d["action"][i,0]),
                   **fields("requested_world",d["requested"][i,0]),
                   **fields("sim_world",d["after"][i,0]), **fields("M_base",initial),
                   **fields("T_base",target[i,0]), requested_mm=d["request_mm"][i,0],
                   target_mm=mm(target[i,0]-initial), original_mm=d["actual"][i,0], budget_mm=L*1000,
                   first_stop=box["cause"], position_stop=geo["cause"], counterfactual=True)
        for k, p in plans.items():
            row[k+"_mm"] = mm(p[i,-1,1:4]-initial)
            row[k+"_duration_s"] = p[i,0,0]
        rows.append(row)
    write(out/"reach.csv", rows)
    np.savez_compressed(out/"reach_plans.npz", ms=np.arange(1,126), counterfactual=True, **plans)
    return rows


def event_fields(prefix, index, cause):
    hit = index < 200
    return {prefix+"_cause": cause, prefix+"_step": index+1 if hit else None,
            prefix+"_s": index/20 if hit else None}


def push(exe, out):
    d = inputs("push")
    initial = d["M"][:,0]
    rows = []
    traces = dict(measured=d["M"], measured_after=base(d["next"][:,:,:3]),
                  requested=base(d["requested"]), adapted=d["T"], native=d["sim"],
                  baseline_end=np.array([int(d["events"][i,"box"]["accepted_prefix"]) for i in range(100)]))
    for label, t in [("adapted",d["T"]), ("native",d["sim"])]:
        origin = initial if label=="adapted" else base(d["before"][:,0])
        delta = mm(np.diff(t, axis=1, prepend=origin[:,None]))
        for profile, limits in PROFILES.items():
            key = label+"_"+profile
            path = plan(exe, initial, t, limits, 50, 50)[:,:,0]
            c = path[:,:,1:4]
            prior_c = np.concatenate((initial[:,None], c[:,:-1]), axis=1)
            traces[key] = path
            # This extra probe only asks what the position slice sees if M follows C exactly.
            for i, m in enumerate(prior_c):
                frozen = d["events"][i,"box"]
                events = event_fields("frozen",int(frozen["accepted_prefix"]),frozen["cause"])
                for scope in ("box","geometry"):
                    s = shadow("push",m,t[i],m[None],scope=="box")
                    j = int(s["end"][0])
                    cause = NAMES[s["stops"][0,j]] if j<200 else "none"
                    events.update(event_fields(scope,j,cause))
                rows.append(dict(row=i, targets=label, dynamics=profile,
                                 request_mm=d["request_mm"][i].mean(), delta_mm=delta[i].mean(),
                                 clip=d["rate"][i].mean() if label=="adapted" else 0.,
                                 path_mm=delta[i].sum(), progress_mm_s=delta[i].sum()/10,
                                 gap_pre_mm=mm(t[i]-m).mean(),gap_post_mm=mm(t[i]-c[i]).mean(),
                                 gap_peak_mm=mm(t[i]-m).max(), tracking_assumed_mm=0.,
                                 command_step_mm=mm(c[i]-m).mean(), command_first_mm=mm(c[i,0]-m[0]),
                                 mjx_step_mm=d["actual"][i].mean(),mjx_first_mm=d["actual"][i,0],
                                 mjx_gap_mm=mm(d["sim"][i]-d["M"][i]).mean(), **events))
    write(out/"push.csv",rows)
    np.savez_compressed(out/"push_plans.npz", **traces)
    return rows


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("planner", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    reach(args.planner.resolve(), args.out)
    push(args.planner.resolve(), args.out)


if __name__ == "__main__":
    main()
