"""Generate paired policy replay results from sealed simulation files."""

import argparse
import numpy as np
from .common import CFG
from .statistics_io import MET, save, load, simulation, sim_summary, stats, ci, longest
from .replay import (
    CASES,
    NAMES,
    L,
    observe,
    shadow,
    verify_prefix,
    accepted_target,
    schemes,
    positions,
    schedule,
    targets,
    response,
    norm,
    unit,
    first,
)


def actions(task, items):
    stack = lambda key: np.concatenate([r[key] for r in items])
    a = stack("action")
    n = norm(a[:, :3])
    output = []
    for group, mask in [
        ("all", n >= 0),
        ("through_first", stack("pre")),
        ("post", stack("post")),
        ("failed", ~stack("success")),
        ("successful", stack("success")),
        ("first_only", stack("hit")),
        ("before_first", stack("pre") & ~stack("hit") & stack("success")),
    ]:
        for name, x in dict(
            x=a[:, 0],
            y=a[:, 1],
            z=a[:, 2],
            grip=a[:, 3],
            norm=n,
            requested_mm=stack("requested"),
            actual_mm=stack("actual"),
            adapted_mm=stack("adapted"),
            diff_norm=stack("diff"),
            reduction=stack("reduction"),
            cosine=stack("dots"),
            turn_deg=stack("turn"),
        ).items():
            output.append(dict(task=task, group=group, field=name, **stats(x[mask])))
        for v in (0.9, 0.95, 0.99):
            high = abs(a) >= v
            for key, x in dict(
                any=high[:, :3].any(1),
                all=high[:, :3].all(1),
                x=high[:, 0],
                y=high[:, 1],
                z=high[:, 2],
                grip=high[:, 3],
            ).items():
                output.append(dict(task=task, group=group, field=f"{key}_ge_{v}", **stats(x[mask])))
    return output


def phases(task, items):
    stack = lambda key: np.stack([r[key] for r in items])
    mag = norm(stack("action")[:, :, :3])
    rev = stack("rev")
    dist = stack("distance") * 1000
    masks = {
        "all": mag >= 0,
        "through_first": stack("pre"),
        "post": stack("post"),
        "successful": stack("success"),
        "failed": ~stack("success"),
        "reversal": rev,
        "not_reversal": ~rev & np.isfinite(stack("dots")),
    }
    for l in np.unique(stack("label")):
        masks["phase_" + l] = stack("label") == l
    for low, high in zip([0, 30, 50, 60, 100, 150, 200], [30, 50, 60, 100, 150, 200, 1000]):
        masks[f"goal_{low}_{high}"] = (dist >= low) & (dist < high)
    for lag in (-3, -2, -1, 0, 1, 2, 3):
        for name in ["rev", "contact_start", "hit"]:
            mask = np.roll(stack(name), lag, axis=1)
            if lag > 0:
                mask[:, :lag] = False
            elif lag < 0:
                mask[:, lag:] = False
            masks[f"{name}_{lag}"] = mask
    for l, h in zip(
        [0, 0.01, 0.05, 0.1, 0.2, 0.4, 0.8, 1, 1.4], [0.01, 0.05, 0.1, 0.2, 0.4, 0.8, 1, 1.4, 2]
    ):
        for group in ("reversal", "not_reversal"):
            masks[f"{group}_{l}_{h}"] = masks[group] & (mag >= l) & (mag < h)
    for k in [0, 5]:
        B = stack("B" + str(k))
        for name, mask in masks.items():
            if mask.any():
                yield dict(
                    task=task,
                    bias=k,
                    group=name,
                    n=int(mask.sum()),
                    norm=mag[mask].mean(),
                    goal_mm=dist[mask].mean(),
                    budget_mm=B[mask].mean() * 1000,
                    R_mm=(L - B[mask]).mean() * 1000,
                    budget_reject=(B[mask] > L).mean(),
                    workspace_admit=stack("ok" + str(k))[mask].mean(),
                    clip=stack("clip")[mask].mean(),
                    lead_mm=stack("lead")[mask].mean() * 1000,
                )


def replay_task(task):
    MET.mkdir(exist_ok=True, parents=True)
    hz = CFG[task]["hz"]
    items = []
    ep = []
    ticks = []
    hist = []
    alerts = []
    raw = []
    for i in range(CFG["rows"]):
        d = load(task, i)
        z = observe(task, d, i)
        m, t, c, k = z["m"], z["t"], z["c"], z["k"]
        pre = np.arange(len(t)) <= k
        uid = dict(task=task, row=i, seed=i // 20)
        full = shadow(task, m, t, c, True)
        geom = shadow(task, m, t, c, False)
        for group, s in [("box", full), ("geometry", geom)]:
            reasons = verify_prefix(task, m, t, c, s, group == "box")
            for index, (b, dr) in enumerate(CASES):
                j = s["end"][index]
                issue = s["issue"][index]
                B = s["budget"][index]
                valid = issue >= 0
                exists = j < len(t)
                cause = (
                    NAMES[s["stops"][index, j]]
                    if exists and valid[j]
                    else ("unknown" if exists else "none")
                )
                hist.append(
                    dict(
                        **uid,
                        scope=group,
                        bias=b,
                        direction=dr,
                        success=int(k < len(t)),
                        accepted_prefix=j,
                        stop=int(exists),
                        cause=cause,
                        reason=reasons[index],
                        explicit=int(cause in ("authorization", "budget", "workspace_segment")),
                        step=j + 1 if exists else None,
                        seconds=j / hz if exists else None,
                        goal_mm=z["distance"][j] * 1000 if exists else None,
                        phase=z["label"][j] if exists else None,
                        success_before=int(k < j),
                        events=valid.sum(),
                        ok=(issue == 0).sum(),
                        pre=(pre & valid).sum(),
                        ok_pre=(pre & (issue == 0)).sum(),
                        min_R_mm=(L - np.nanmax(B)) * 1000,
                        mean_R_mm=(L - np.nanmean(B)) * 1000,
                        track_mm=np.nanmean(s["track"][index]) * 1000,
                        plan_mm=np.nanmean(s["plan"][index]) * 1000,
                        lead_mm=s["gap"].mean() * 1000,
                        max_plan_mm=np.nanmax(s["plan"][index]) * 1000,
                        both_clear=((issue == 0) & (s["gap"] <= L)).sum(),
                    )
                )
        raw.append(
            (
                full["issue"],
                full["stops"],
                geom["issue"],
                geom["stops"],
                full["budget"].astype("f4"),
                full["end"],
                geom["end"],
            )
        )
        a = d["action"]
        n = norm(a[:, :3])
        req = norm(z["req"])
        adapted = norm(z["delta"])
        actual = norm(d["displacement"])
        reduction = 1 - adapted / np.maximum(req, 1e-14)
        turn = np.degrees(np.arccos(np.clip((unit(z["req"]) * unit(z["delta"])).sum(1), -1, 1)))
        turn[(req < 1e-12) | (adapted < 1e-12)] = np.nan
        drift = norm(t - z["sim"])
        contact = d["contact"][:, 11] > 0 if task == "push" else np.zeros(len(t), bool)
        start = contact & ~np.r_[False, contact[:-1]]
        ep.append(
            dict(
                **uid,
                success=int(k < len(t)),
                first=k + 1 if k < len(t) else None,
                avg_norm=n.mean(),
                rev=z["rev"].sum() / max(1, np.isfinite(z["dots"]).sum()),
                axis_change=z["axes"][1:].mean(),
                longest_same=longest(z["dots"] > 0) + 1,
                zero=(n <= 1e-6).mean(),
                small=((n > 1e-6) & (n <= 0.05)).mean(),
                correction=((n > 1e-6) & (n <= 0.05) & z["rev"]).mean(),
                near_zero_jitter=((n <= 1e-6) & z["axes"]).mean(),
                smooth=norm(np.diff(a, axis=0)).mean(),
                rate_clip=z["rate"].mean(),
                box_clip=z["box"].mean(),
                consecutive=longest(z["rate"]),
                raw_mm=req.sum() * 1000,
                adapted_mm=adapted.sum() * 1000,
                net_diff_mm=norm(z["req"].sum(0) - z["delta"].sum(0)) * 1000,
                mae_mm=abs(req - adapted).mean() * 1000,
                actual_ratio=actual.sum() / req.sum(),
                drift_rmse_mm=np.sqrt(np.mean(drift**2)) * 1000,
                drift_final_mm=drift[-1] * 1000,
                lead_mm=full["gap"].mean() * 1000,
                lead_max=full["gap"].max() * 1000,
                growth_mm_s=np.diff(full["gap"]).mean() * hz * 1000,
                contact=contact.sum(),
            )
        )
        data = dict(
            action=a,
            pre=pre,
            post=~pre,
            hit=np.arange(len(t)) == k,
            success=np.full(len(t), k < len(t)),
            requested=req * 1000,
            adapted=adapted * 1000,
            actual=actual * 1000,
            turn=turn,
            reduction=reduction,
            diff=np.r_[np.nan, norm(np.diff(a, axis=0))],
            dots=z["dots"],
            rev=z["rev"],
            distance=z["distance"],
            label=z["label"],
            contact_start=start,
            clip=z["rate"] | z["box"],
            lead=full["gap"],
        )
        for b in (0, 5):
            ix = 0 if b == 0 else CASES.index((b, "X"))
            data["B" + str(b)] = full["budget"][ix]
            data["ok" + str(b)] = full["issue"][ix] == 0
            rows = schemes(task, z, full, ix)
            for subset, stop in [("all", len(t)), ("prefix", min(len(t), full["end"][ix] + 1))]:
                flags = full["issue"][ix, :stop] != 0
                unknown = np.isin(full["stops"][ix, :stop], [1, 2, 6])
                for method, ind in dict(
                    B=[bool(x["independent_over"]) for x in rows],
                    C=[x["shared_over"] for x in rows],
                    D=[x["temporal"] for x in rows],
                    E=[x["target_over"] or bool(x["request_over"]) for x in rows],
                    F=[x["combined"] for x in rows],
                ).items():
                    other = np.array(ind[:stop])
                    alerts.append(
                        dict(
                            **uid,
                            bias=b,
                            subset=subset,
                            method=method,
                            baseline_only=sum(flags & ~other & ~unknown),
                            independent_only=sum(~flags & other & ~unknown),
                            both=sum(flags & other & ~unknown),
                            clear=sum(~flags & ~other & ~unknown),
                            unknown=sum(unknown),
                        )
                    )
        items.append(data)
        end = full["end"][0]
        accepted = accepted_target(t, end)
        for j in range(len(t)):
            tick = dict(
                **uid,
                step=j + 1,
                time=j / hz,
                stage=z["label"][j],
                pre=int(pre[j]),
                success=int(d["success"][j]),
                goal_mm=z["distance"][j] * 1000,
                norm=n[j],
                x=a[j, 0],
                y=a[j, 1],
                z=a[j, 2],
                grip=a[j, 3],
                reversal=int(z["rev"][j]),
                axes=int(z["axes"][j]),
                cos=z["dots"][j],
                contact=int(contact[j]),
                raw_mm=req[j] * 1000,
                adapted_mm=adapted[j] * 1000,
                actual_mm=actual[j] * 1000,
                reduction=reduction[j],
                rate_clip=int(z["rate"][j]),
                box_clip=int(z["box"][j]),
                drift_mm=drift[j] * 1000,
                lead_mm=full["gap"][j] * 1000,
                B0=data["B0"][j] * 1000,
                B5=data["B5"][j] * 1000,
                pass0=int(data["ok0"][j]),
                pass5=int(data["ok5"][j]),
                counterfactual=int(j > end),
                prefix_accepted=int(j < end),
                diagnosis5=rows[j]["diagnosis"],
                plan5=rows[j]["plan_mm"],
                tracking5=rows[j]["track_mm"],
            )
            for name, val in dict(M=m, T=t, sim=z["sim"], accepted=accepted, delta=z["delta"]).items():
                for axis, value in zip("xyz", val[j]):
                    tick[name + axis] = value
            ticks.append(tick)
    names = ["issue", "stops", "geo_issue", "geo_stops", "budget_m", "end", "geo_end"]
    with (MET / (task + "_shadow.npz")).open("xb") as f:
        np.savez_compressed(
            f, cases=np.array(CASES), **{k: np.stack(v) for k, v in zip(names, zip(*raw))}
        )
    save(task + "_timestep_metrics.csv.gz", ticks)
    save(task + "_episode_metrics.csv", ep)
    save(task + "_action_distribution.csv", actions(task, items))
    save(task + "_phase_metrics.csv", phases(task, items))
    save(task + "_rejection_cases.csv.gz", hist)
    save(task + "_supervision_disagreement.csv", alerts)
    save(task + "_compatibility.csv", aggregate(hist))


def aggregate(rows):
    for scope in ("box", "geometry"):
        group = [r for r in rows if r["scope"] == scope]
        for b, dr in CASES + [(v, "fixed7") for v in CFG["bias_mm"][1:]]:
            records = [
                r
                for r in group
                if r["bias"] == b
                and (
                    r["direction"] == dr
                    or (dr == "fixed7" and r["direction"] in ["X", "-X", "Y", "-Y", "Z", "-Z", "XYZ"])
                )
            ]
            total = lambda k: sum(r[k] for r in records)
            pct = np.mean([r["ok"] / r["events"] for r in records if r["events"]])
            per = np.array([r["ok"] / r["events"] for r in records]).reshape(100, -1).mean(1)
            mean = lambda k: np.mean([r[k] for r in records])
            yield dict(
                task=records[0]["task"],
                scope=scope,
                bias=b,
                direction=dr,
                accept=total("ok") / total("events"),
                pre=total("ok_pre") / total("pre"),
                stopped=mean("stop"),
                explicit=mean("explicit"),
                no_stop=1 - mean("stop"),
                before=mean("success_before"),
                before_given_success=(
                    total("success_before") / total("success") if total("success") else None
                ),
                mean_R=mean("mean_R_mm"),
                min_R=min(r["min_R_mm"] for r in records),
                episode_mean=pct,
                **ci(per),
            )


def frequency(task):
    hz = CFG[task]["hz"]
    summaries = []

    def stream():
        for i in range(CFG["rows"]):
            d = load(task, i)
            for rate in CFG["rates"]:
                idx, new = schedule(200, hz, rate)
                m = positions(task, d["tcp"][idx])
                t, _, _, _ = targets(task, m[new], d["action"][idx[new]], rate)
                t = t[np.cumsum(new) - 1]
                b = norm(m - t)
                first_fail = first(((b > L) & new) | np.r_[False, norm(m[1:] - t[:-1]) > L]).item()
                fixed = dict(
                    m=m,
                    c=m,
                    t=t,
                    track=np.zeros(len(t)),
                    target=b,
                    budget=b,
                    length=np.cumsum(norm(np.diff(np.vstack([m[0], t]), axis=0))),
                )
                for name in ("fixed", "ideal", "first_order", "delay", "speed", "accel"):
                    vals, end = (
                        (fixed, first_fail if first_fail < len(t) else None)
                        if name == "fixed"
                        else response(task, d, rate, name, idx, new)
                    )
                    info = dict(task=task, row=i, hz=rate, model=name)
                    summaries.append(
                        dict(
                            **info,
                            new=new.sum(),
                            time=end / rate if end is not None else None,
                            step=end + 1 if end is not None else None,
                            stop=int(end is not None),
                            acceptance=np.mean(vals["budget"][new] <= L),
                            progress=vals["length"][-1] * 1000,
                            track=vals["track"].mean() * 1000,
                            target=vals["target"].mean() * 1000,
                            max_B=vals["budget"].max() * 1000,
                        )
                    )
                    for j, k in enumerate(idx):
                        yield dict(
                            **info,
                            time=j / rate,
                            source=k + 1,
                            new=int(new[j]),
                            counterfactual=int(end is not None and j > end),
                            track=vals["track"][j],
                            target=vals["target"][j],
                            B=vals["budget"][j],
                            path=vals["length"][j],
                            **{v + a: x for v in ("m", "c", "t") for a, x in zip("xyz", vals[v][j])},
                        )

    save(task + "_frequency.csv.gz", stream())
    save(task + "_frequency_comparison.csv", summaries)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("stage", choices=["simulation", "replay", "frequency", "plots"])
    parser.add_argument("--task", choices=["push", "reach"])
    args = parser.parse_args()
    if args.stage == "simulation":
        data = [r for t in ("push", "reach") for r in simulation(t)]
        save("simulation.csv", data)
        save("simulation_summary.csv", sim_summary(data))
    elif args.stage == "plots":
        from .plotting import plot

        plot()
    else:
        for task in [args.task] if args.task else ("reach", "push"):
            (frequency if args.stage == "frequency" else replay_task)(task)
