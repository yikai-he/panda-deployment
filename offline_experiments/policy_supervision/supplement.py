"""Paired statistics, direction controls, and independent uniform reference."""

import csv
import gzip
from collections import Counter
import numpy as np
from .common import CFG, OUT, check
from .replay import CASES, L, norm, positions, shadow, targets
from .statistics_io import MET, save, stats, ci, load


def read(name):
    path = MET / name
    with gzip.open(path, "rt") if name.endswith(".gz") else path.open() as f:
        return list(csv.DictReader(f))


def get(rows, k):
    return np.array([float(r[k]) if r[k] else np.nan for r in rows])


def uniform():
    rng = np.random.default_rng(CFG["rng"])
    grid = rng.uniform(-100, 100, (1000000, 3))
    for b in CFG["bias_mm"]:
        passed = norm(grid + [b, 0, 0]) + b <= L * 1000
        yield dict(
            bias=b,
            n=len(grid),
            accepted=passed.sum(),
            empirical=passed.mean(),
            theoretical=4 * np.pi * (20 - b) ** 3 / 3 / 200**3,
            relative=(1 - b / 20) ** 3,
        )


def paired(task):
    traces = np.load(MET / (task + "_shadow.npz"))
    ticks = read(task + "_timestep_metrics.csv.gz")
    ep = read(task + "_episode_metrics.csv")
    pre = get(ticks, "pre").reshape(100, 200) > 0
    success = get(ep, "success").astype(bool)
    for k in (
        "rate_clip",
        "box_clip",
        "rev",
        "avg_norm",
        "consecutive",
        "drift_final_mm",
        "lead_max",
        "lead_mm",
        "mae_mm",
        "drift_rmse_mm",
        "actual_ratio",
        "raw_mm",
        "adapted_mm",
        "net_diff_mm",
    ):
        v = get(ep, k)
        yield dict(task=task, scope="simulation_adapter", bias=None, field=k, **stats(v), **ci(v))
    for scope, key, end_key in [("box", "issue", "end"), ("geometry", "geo_issue", "geo_end")]:
        issue = traces[key]
        for b in CFG["bias_mm"]:
            ix = [0] if not b else [j for j, (r, d) in enumerate(CASES) if r == b][:7]
            passes = issue[:, ix] == 0
            rates = passes.mean((1, 2))
            stops = traces[end_key][:, ix] < 200
            delta = rates - (issue[:, 0] == 0).mean(1)
            prefix = traces[end_key][:, ix]
            steps = np.where(stops, prefix + 1, np.nan)
            observed = np.isfinite(steps).sum(1)
            mean_step = np.divide(
                np.nansum(steps, axis=1), observed, out=np.full(len(pre), np.nan), where=observed != 0
            )
            for name, v in dict(
                accept=rates,
                paired_change=delta,
                stop=stops.mean(1),
                first_conditional=mean_step,
                accepted_prefix=prefix.mean(1),
                ok_success=rates[success],
                ok_fail=rates[~success],
                through_success=(passes * pre[:, None]).mean(1).sum(1) / pre.sum(1),
            ).items():
                yield dict(task=task, scope=scope, bias=b, field=name, **stats(v), **ci(v))


def controls():
    for task in ("push", "reach"):
        ticks = read(task + "_timestep_metrics.csv.gz")
        x = lambda k: get(ticks, k)
        rev = x("reversal") > 0
        valid = x("step") > 1
        for b in (0, 5):
            B = x("B" + str(b))
            # Direct standardization on shared 0.01-wide norm bins, reversal weights.
            pairs = []
            bins = np.floor(x("norm") * 100).astype(int)
            for j in np.unique(bins):
                for mask in [valid & (bins == j)]:
                    a = mask & rev
                    z = mask & ~rev
                    if a.any() and z.any():
                        pairs.append((a.sum(), (B[a] > 20).mean(), (B[z] > 20).mean()))
            w, v, z = np.array(pairs).T
            yield dict(
                task=task,
                bias=b,
                matched=int(w.sum()),
                total=int(rev.sum()),
                rev=np.mean(B[rev] > 20),
                control=np.mean(B[~rev & valid] > 20),
                matched_rev=np.average(v, weights=w),
                matched_control=np.average(z, weights=w),
            )


def selected():
    for task in ("push", "reach"):
        r = read(task + "_rejection_cases.csv.gz")
        for scope in ("box", "geometry"):
            for b in CFG["bias_mm"]:
                sub = [
                    x
                    for x in r
                    if x["scope"] == scope
                    and int(x["bias"]) == b
                    and x["direction"] in ("none", "X", "-X", "Y", "-Y", "Z", "-Z", "XYZ")
                ]
                reasons = Counter(x["cause"] for x in sub)
                for cause, n in reasons.items():
                    g = [x for x in sub if x["cause"] == cause]
                    yield dict(
                        task=task,
                        scope=scope,
                        bias=b,
                        cause=cause,
                        n=n,
                        share=n / len(sub),
                        most_common_phase=Counter(x["phase"] for x in g).most_common(1)[0][0],
                        mean_first=np.mean(get(g, "step")) if cause != "none" else None,
                    )


def alignment(task):
    # Positive projection: target ahead along local simulated TCP displacement.
    rows = read(task + "_timestep_metrics.csv.gz")

    def coords(k):
        return np.stack([get(rows, k + x) for x in "xyz"], 1).reshape(100, 200, 3)

    target = coords("T")
    m = coords("M")
    sim = coords("sim")
    stages = np.array([r["stage"] for r in rows]).reshape(100, 200)
    lead = target - m
    displacement = np.diff(m, axis=1, append=m[:, -1:])
    motion = norm(displacement)
    projection = (lead * displacement).sum(-1) / np.maximum(motion, 1e-14)
    planned = norm(lead + np.array([0.005, 0, 0]))
    for stage in ["all", *np.unique(stages)]:
        group = (stages == stage) if stage != "all" else np.ones_like(motion, bool)
        moving = group & (motion > 0.0001)
        gap = norm(lead)[group]
        plan = planned[group]
        yield dict(
            task=task,
            phase=stage,
            n=group.sum(),
            mean_gap_mm=gap.mean() * 1000,
            max_gap_mm=gap.max() * 1000,
            original_gap_mm=norm(sim - m)[group].mean() * 1000,
            moving=moving.sum(),
            ahead_fraction=(projection[moving] > 0).mean() if moving.any() else None,
            signed_mean_mm=projection[moving].mean() * 1000 if moving.any() else None,
            mean_plan5_mm=plan.mean() * 1000,
            peak_plan5_mm=plan.max() * 1000,
            corr_q_p5=np.corrcoef(gap, plan)[0, 1] if len(gap) > 1 else None,
        )


def wrapper():
    for i in range(CFG["rows"]):
        seed = i // 20
        with np.load(OUT / "trajectories/push_adapted" / f"{seed}-{i:03}.npz") as ff:
            d = dict(ff)
        check(d)
        orig = load("push", i)
        assert np.array_equal(d["obs"][0], orig["obs"][0])
        m = positions("push", d["tcp"])
        t, delta, rate, box = targets("push", m, d["action"], 20)
        sim = positions("push", d["after"])
        rmse = np.sqrt(np.mean(norm(sim - t) ** 2))
        for full in [True, False]:
            s = shadow("push", m, t, m[None], full)
            yield dict(
                row=i,
                scope="box" if full else "geometry",
                original=int(orig["success"].any()),
                adapted=int(d["success"].any()),
                reward=d["reward"].sum(),
                final=int(d["success"][-1]),
                phys=int(d["physical"].any()),
                final_distance=d["distance"][-1] * 1000,
                clip=rate.mean(),
                box_clip=box.mean(),
                rmse_mm=rmse * 1000,
                peak_mm=norm(sim - t).max() * 1000,
                step_accept=(s["issue"] == 0).mean(),
                end=s["end"][0],
            )


if __name__ == "__main__":
    import sys

    if "--wrapper" in sys.argv:
        save("push_closed_loop.csv", wrapper())
    else:
        save("uniform.csv", uniform())
        save("paired.csv", (r for task in ("push", "reach") for r in paired(task)))
        save("matched_reversal.csv", controls())
        save("causes.csv", selected())
        save("alignment.csv", (r for task in ("push", "reach") for r in alignment(task)))
