"""Paired, read-only analysis of the three trajectory collections."""

import csv
import hashlib
import json
from pathlib import Path
import numpy as np
from offline_experiments.reach_ruckig.supervision_5b import runs
from offline_experiments.motion import load_offline

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results"
A = ROOT.parent / "policy_supervision/results/study01/trajectories/reach"
B = ROOT.parent / "reach_ruckig/results"
CFG = json.loads((OUT / "config.json").read_text())
LIMITS = load_offline()
HZ = CFG["physics_hz"]
SPECIAL = (16, 27, 51, 96, 99)


def norm(x):
    return np.linalg.norm(x, axis=-1)


def reversals(x, floor):
    ok = norm(x) >= floor
    return np.r_[False, ok[1:] & ok[:-1] & ((x[1:] * x[:-1]).sum(1) < 0)]


def first(hit):
    return int(np.argmax(hit)) + 1 if hit.any() else None


def summary(rows):
    out = {}
    for key in rows[0]:
        if key in ("group", "scene", "termination"):
            continue
        vals = [r[key] for r in rows if r[key] is not None]
        out[key] = float(np.mean(vals)) if vals else None
    return out


def write_csv(name, rows):
    with (OUT / name).open("w") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def shadow(i, d):
    # Phase 5B measured-commanded and measured-target tests at each physics tick.
    s, e = d["start_tick"], d["end_tick"]
    m = d["obs"][:, :3].astype(float)
    results = []
    for key, start, err in (
        ("tracking", norm(m - d["before"]), norm(d["tcp"] - d["path"][:, 1:4])),
        ("target", norm(m - d["target"]), d["residual"]),
    ):
        threshold = getattr(LIMITS, key + "_error_limit_m")
        assert threshold == CFG["shadow_m"]
        gaps = []
        for j, (l, r) in enumerate(zip(s, e)):
            # Start and post-step samples. Zero duration for boundary-only hits.
            over = np.r_[start[j], err[l:r]] > threshold
            if over.any():
                gaps.append(l + int(over.argmax()))
        high = err > threshold
        complete = d["status"] == "motion_completed"
        during = np.maximum.reduceat(err, s)
        results.append(
            dict(
                scene=i,
                error=key,
                start_mean_mm=start.mean() * 1000,
                start_max_mm=start.max() * 1000,
                start_over=int((start > threshold).sum()),
                peak_mm=during.max() * 1000,
                mean_peak_mm=during.mean() * 1000,
                end_mean_mm=(
                    err[e[complete] - 1].mean() * 1000 if complete.any() else None
                ),
                end_max_mm=(
                    err[e[complete] - 1].max() * 1000 if complete.any() else None
                ),
                end_over=int((err[e[complete] - 1] > threshold).sum()),
                first_s=min(gaps) / HZ if gaps else None,
                over_s=high.sum() / HZ,
                longest_s=max(runs([high]), default=0) / HZ,
                completed_with_exceedance=int(
                    (complete & (np.maximum(start, during) > threshold)).sum()
                ),
            )
        )
    return results


def episode(group, i, d):
    sync = group == "C"
    o = d["obs"].astype(float)
    m = o[:, :3]
    goal = o[0, 36:]
    a = d["action"][:, :3].astype(float)
    n = len(a)
    x = d["next"][:, :3].astype(float)
    delta = x - m
    t = d["end_tick"] / HZ if sync else np.arange(1, n + 1) / 8
    dt = np.diff(t, prepend=0)
    distance = norm(x - goal) * 1000
    hit = d["success"]
    assert np.array_equal(hit, distance <= 50)
    k = first(hit)
    axis = (goal - m[0]) / norm(goal - m[0])
    rev = reversals(a, 1e-6)
    turn = reversals(delta, 0.0005)
    # Exact same 8 Hz measurement grid for the final 5 seconds in every arm.
    full = np.vstack((m[0], d["tcp"] if sync else x))
    stride = 12 if sync else 1
    enough = len(full) > 40 * stride
    tail = full[-1 - 40 * stride :: stride]
    tail_delta = np.diff(tail, axis=0)
    path = norm(tail_delta).sum() * 1000
    sustained = bool((norm(tail - goal) <= 0.05).all())
    # Detect reversals on the two native event sequences as well as fixed-grid motion.
    mask = t > t[-1] - 5
    oscillating = path > 20 and (
        reversals(tail_delta, 0.0005).sum() >= 4 or turn[mask].sum() >= 4
    )
    end_ok = not sync or d["status"][-1] == "motion_completed"
    sample = full[::stride]
    budget = sample[:201]
    tail25 = budget[-41:] if t[-1] >= 25 else tail
    length25 = norm(np.diff(tail25, axis=0)).sum() * 1000
    sustained25 = bool((norm(tail25 - goal) <= 0.05).all())
    r = dict(
        group=group,
        scene=i,
        termination=(
            "budget"
            if n == 200 and end_ok
            else (str(d["status"][-1]) if not end_ok else "episode_time_limit")
        ),
        decisions=n,
        physics_steps=int(round(t[-1] * HZ)),
        duration_s=t[-1],
        hz=n / t[-1],
        interval_s=dt.mean(),
        once=hit.any(),
        final=hit[-1],
        sustained=sustained,
        stable=sustained and path <= 5 and end_ok,
        first=k,
        first_s=t[k - 1] if k else None,
        decision_hit=(norm(m - goal) <= 0.05).any(),
        final_mm=distance[-1],
        minimum_mm=distance.min(),
        max_overshoot_mm=max(0.0, ((x - goal) @ axis).max() * 1000),
        action_reversals=rev.sum(),
        tcp_reversals=turn.sum(),
        oscillation=oscillating,
        exit=(hit[:-1] & ~hit[1:]).any(),
        tail_path_mm=path,
        tail40_path_mm=norm(delta[-40:]).sum() * 1000,
        tail40_hit=hit[-40:].all(),
        tail40_reversals=rev[-40:].sum(),
        tail5_reversals=rev[mask].sum(),
        final_125ms_speed_mm_s=norm(tail_delta[-1]) * 8000,
        magnitude=norm(a).mean(),
        request_mm=norm(a).mean() * 100,
        measured_mm=norm(delta).mean() * 1000,
        within_budget_final=norm(budget[-1] - goal) <= 0.05 if t[-1] >= 25 else hit[-1],
        budget_path_mm=length25,
        budget_stable=sustained25 and length25 <= 5,
        budget_duration_s=min(t[-1], 25.0),
        at25=norm(full[200 * stride] - goal) <= 0.05 if t[-1] >= 25 else None,
        by25=(norm(full[: 200 * stride + 1 : stride] - goal) <= 0.05).any(),
        distance25_mm=norm(full[200 * stride] - goal) * 1000 if t[-1] >= 25 else None,
    )
    if not enough:
        for field in ("sustained","stable","tail_path_mm","oscillation","budget_path_mm","budget_stable"):
            r[field] = None
    if sync:
        complete = d["status"] == "motion_completed"
        y = full[1:]
        ph = norm(y - goal) <= 0.05
        r.update(
            wall_s=float(d["wall_s"]),
            completed=complete.sum(),
            timeout=(d["status"] == "motion_timeout").sum(),
            not_converged=(d["status"] == "motion_not_converged").sum(),
            completion_hit=(hit & complete).any(),
            physical_hit=ph.any(),
            transit_only_motions=int((np.logical_or.reduceat(ph,d["start_tick"]) & ~hit).sum()),
            first_motion_s=float(dt[0]),
            physical_first_s=first(ph) / HZ if ph.any() else None,
            physical_exit=(ph[:-1] & ~ph[1:]).any(),
            physical_min_mm=norm(y - goal).min() * 1000,
            physical_max_overshoot_mm=max(0.0, ((y - goal) @ axis).max() * 1000),
            physical_tail_mm=norm(np.diff(full[-481:], axis=0)).sum() * 1000,
            physical_sustained=ph[-481:].all(),
            physical_stable=ph[-481:].all()
            and norm(np.diff(full[-481:], axis=0)).sum() <= 0.005
            and end_ok,
            physical_by25=ph[:2400].any(),
            physical_pass_only=ph.any() and not (hit & complete).any(),
            decision_interval_s=dt[:-1].mean() if n > 1 else None,
            peak_motion_s=dt.max(),
            final_velocity_mm_s=norm(d["velocity"][-1]) * 1000,
            residual_mm=(
                d["residual"][d["end_tick"][complete] - 1].mean() * 1000
                if complete.any()
                else None
            ),
            final_residual_mm=d["residual"][-1] * 1000,
            mean_motion_s=dt[complete].mean() if complete.any() else None,
            clipped=(abs(d["target"] - m - 0.1 * a) > 1e-8).any(1).sum(),
        )
    if sync and not enough:
        for field in ("physical_tail_mm","physical_sustained","physical_stable"):
            r[field] = None
    return r, (distance, norm(full[::stride] - goal) * 1000, tail)


def read(group, i):
    file = {
        "A": A / f"{i//20}-{i:03}.npz",
        "B": B / f"{i:03}.npz",
        "C": OUT / f"trajectories/{i:03}.npz",
    }[group]
    with np.load(file) as data:
        return (
            dict(data)
            if group == "C"
            else {k: data[k] for k in ("obs", "next", "action", "success")}
        )


def main():
    stats, rows, probes, curves, intervals, durations = {}, [], [], {}, [], []
    for group in "ABC":
        curves[group] = []
        for i in range(100):
            d = read(group, i)
            r, series = episode(group, i, d)
            curves[group].append(series)
            rows.append(r)
            if group == "C":
                probes.extend(shadow(i, d))
                intervals.extend(d["observation_history_interval_s"][1:])
                durations.extend((d["end_tick"] - d["start_tick"]) / HZ)
        group_rows = rows[-100:]
        stats[group] = summary(group_rows)
        stats[group]["n25"] = sum(r["at25"] is not None for r in group_rows)
        for key in ("final", "once", "stable", "oscillation", "exit"):
            stats[group][("" if key in ("exit", "oscillation") else "not_") + key + "_scenes"] = [
                r["scene"]
                for r in group_rows
                if bool(r[key]) == (key in ("exit", "oscillation"))
            ]
    for r in rows[:200]:
        r.update({k: None for k in rows[-1] if k not in r})
    write_csv("episodes.csv", rows)
    write_csv("shadow.csv", probes)
    stats["shadow"] = {}
    for key in ("tracking", "target"):
        sub = [r for r in probes if r["error"] == key]
        stats["shadow"][key] = dict(
            **{
                k: float(max(r[k] for r in sub if r[k] is not None))
                for k in ("start_max_mm", "peak_mm", "end_max_mm", "longest_s")
            },
            **{
                k: float(sum(r[k] for r in sub))
                for k in (
                    "start_over",
                    "end_over",
                    "over_s",
                    "completed_with_exceedance",
                )
            },
            scenes=sum(r["completed_with_exceedance"] > 0 for r in sub),
            earliest_s=min(
                (r["first_s"] for r in sub if r["first_s"] is not None), default=None
            ),
        )
    stats["history_s"] = np.percentile(intervals, [0, 50, 95, 100]).tolist()
    stats["pooled_motion_s"] = float(np.mean(durations))
    # Compare integer ticks at the inclusive 500 ms boundary.
    ticks = np.rint(np.array(intervals)*HZ).astype(int)
    stats["shorter_than_125ms"] = int((ticks < 12).sum())
    stats["watchdog"] = {
        ms: int((ticks * 1000 + ms * HZ >= 500 * HZ).sum())
        for ms in (0, 50, 150, 300, 500, 1000, 2000)
    }
    stats["interval_count"] = len(intervals)
    stats["watchdog_scenes"] = {}
    per_scene = np.split(ticks, np.cumsum([r["decisions"]-1 for r in rows[200:-1]]))
    for ms in stats["watchdog"]:
        stats["watchdog_scenes"][ms] = sum(int((x * 1000 + ms * HZ >= 500 * HZ).any()) for x in per_scene)
    stats["paired25"] = {}
    subset = [r["scene"] for r in rows[200:] if r["at25"] is not None]
    for g in "ABC":
        sub = [r for r in rows if r["group"] == g and r["scene"] in subset]
        stats["paired25"][g] = dict(
            n=len(sub),
            success=sum(int(r["at25"]) for r in sub),
            stable=sum(int(r["budget_stable"]) for r in sub),
            mean_mm=float(np.mean([r["distance25_mm"] for r in sub])),
        )
    stats["paired25"]["scenes"] = subset
    stats["duration_range_s"] = [
        float(f([r["duration_s"] for r in rows[200:]])) for f in (min, max)
    ]
    stats["first_motion_range_s"] = [float(f([r["first_motion_s"] for r in rows[200:]])) for f in (min,max)]
    stats["transit_scenes"] = sum(r["transit_only_motions"]>0 for r in rows[200:])
    stats["total_wall_worker_s"] = sum(r["wall_s"] for r in rows[200:])
    stats["deadline_over_60"] = sum(int(r["duration_s"] > 60) for r in rows[200:])
    stats["pooled_hz"] = 1 / stats["pooled_motion_s"]
    stats["history_mean_s"] = float(np.mean(intervals))
    stats["median_hz"] = float(np.median([r["hz"] for r in rows[200:]]))
    stats["paired_final"] = {
        g: dict(
            gained=[
                j
                for j in range(100)
                if not rows[off + j]["final"] and rows[200 + j]["final"]
            ],
            lost=[
                j
                for j in range(100)
                if rows[off + j]["final"] and not rows[200 + j]["final"]
            ],
        )
        for off, g in ((0, "A"), (100, "B"))
    }

    def sha(p):
        return hashlib.sha256(p.read_bytes()).hexdigest()

    metadata = dict(
        contract=json.loads((A.parents[1] / "maniskill.json").read_text()),
        actor_sha256=json.loads((B / "audit100.json").read_text())["model"],
        archive_audit_sha256=sha(B / "audit100.json"),
        config_sha256=sha(OUT / "config.json"),
        planner_source_sha256=sha(B.parent / "stream.cpp"),
        planner="Ruckig 0.6.5",
        workers=8,
        smoke_scenes=list(range(5)),
        clock="simulation seconds from reset",
        groups=["archived A", "archived B", "synchronous C"],
        scene_count=100,
        trajectory_units="SI",
        episode_times="worker wall from reset to final state, excludes serialization",
    )
    (OUT / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    (OUT / "summary.json").write_text(
        json.dumps(stats, indent=2, allow_nan=False) + "\n"
    )
    from figures import plot

    plot(curves, stats, OUT / "figures")


if __name__ == "__main__":
    main()
