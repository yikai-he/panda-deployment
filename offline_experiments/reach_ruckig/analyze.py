"""Read-only input trajectories. Position probes never feed back into PhysX."""

import csv
import json
from pathlib import Path
import numpy as np
from offline_experiments.policy_supervision.common import check
from offline_experiments.policy_supervision.replay import (
    A as baseline,
    L,
    LIMIT,
    norm,
    positions,
    shadow,
    verify_prefix,
    targets,
)

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
A = HERE.parent / "policy_supervision/results/study01"
KEYS = ("issue", "stops", "geo_issue", "geo_stops")


def write(name, rows):
    with (OUT / name).open("w") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def probes(m, c, t, end_m, end_c):
    result = {}
    for box, prefix in [(True, ""), (False, "geo_")]:
        s = shadow("reach", m, t, c[None], box)
        result[prefix + "first_reason"] = verify_prefix("reach", m, t, c[None], s, box)[0]
        for k in ("issue", "stops", "end"):
            result[prefix + k] = s[k][0]
    inside = lambda p: ((p >= LIMIT.workspace_min) & (p <= LIMIT.workspace_max)).all(-1)
    result.update(
        budget=s["budget"][0],
        gap=s["gap"],
        track=s["track"][0],
        plan_gap=s["plan"][0],
        old=s["old"],
        outside=~inside(m),
        outside_c=~inside(c),
        outside_t=~inside(t),
        outside_segment=~inside(m + t - c),
        drift=np.linalg.norm(m[0] - c[0]),
        initial=norm(t[0] - m[0]),
        post_outside=~inside(end_m),
        post_track=norm(end_m - end_c),
        post_target=norm(end_m - t),
    )
    # Preserve the scalar controller's underlying check and public receipt, even
    # when pre-supervision would already have prevented this hypothetical issue.
    pre, receipt, raw = [], [], []
    for j in range(len(t)):
        pre.append(
            baseline.supervision(
                "Reach", m[j], c[j], m[0], t[j - 1] if j else None, (0.0,) * 3, LIMIT
            )
        )
        r, u = baseline.admission("Reach", m[j], c[j], t[j], None if j else m[0], LIMIT)
        receipt.append(r)
        raw.append(u)
    result.update(pre=np.array(pre), receipt=np.array(receipt), underlying=np.array(raw))
    assert np.array_equal(result["issue"] != 0, result["receipt"] != "")
    assert np.array_equal(result["stops"] != 0, (result["pre"] != "") | (result["issue"] != 0))
    return result


def episode(i, group, d, archived):
    check(d)
    o, n = d["obs"].astype(float), d["next"].astype(float)
    m, end = o[:, :3], n[:, :3]
    goal = o[0, 36:]
    a = d["action"][:, :3].astype(float)
    t = m + 0.1 * a
    dist = norm(end - goal) * 1000
    hit = d["success"]
    assert np.array_equal(hit, dist <= 50)
    first = np.argmax(hit) + 1 if hit.any() else np.nan
    mag = norm(a)
    eligible = (mag[1:] >= 1e-6) & (mag[:-1] >= 1e-6)
    rev = np.r_[False, eligible & ((a[1:] * a[:-1]).sum(1) < 0)]
    initial = (goal - m[0]) / norm(goal - m[0])
    overshoot = max(0.0, ((end - goal) @ initial).max() * 1000)
    moved = norm(end - m) * 1000
    common = dict(
        distance=dist,
        magnitude=mag,
        request=mag * 100,
        measured=moved,
        residual=norm(t - end) * 1000,
        reversal=rev,
        success=hit,
        start_distance=norm(m - goal) * 1000,
    )
    if group == "B":
        np.testing.assert_array_equal(t, d["target"])
        np.testing.assert_array_equal(d["start"][1:], d["path"][:-1, -1, 1:])
        c, ce = d["before"], d["after"]
        common.update(
            planned=norm(ce - c) * 1000,
            tracking=norm(ce - end) * 1000,
            unfinished=d["path"][:, 0, 0] > 0.125,
        )
        tm, _, _, clipped = targets("reach", positions("reach", m), d["action"], 8)
        common["clipped"] = clipped
        s = probes(
            positions("reach", m),
            positions("reach", c),
            tm,
            positions("reach", end),
            positions("reach", ce),
        )
        common.update(s)
    else:
        common.update({k: archived[k][i] for k in KEYS})
    record = dict(
        group=group,
        row=i,
        once=hit.any(),
        final=hit[-1],
        first=first,
        seconds=first / 8,
        final_mm=dist[-1],
        min_mm=dist.min(),
        overshoot_mm=overshoot,
        reversals=rev.sum(),
        eligible=eligible.sum(),
        exits=(hit[:-1] & ~hit[1:]).sum(),
        tail_ptp_mm=np.ptp(dist[-40:]),
        tail_path_mm=moved[-40:].sum(),
        tail_reversals=rev[-40:].sum(),
        **{
            k: np.mean(common[k])
            for k in ("magnitude", "request", "measured", "residual", "planned", "tracking")
            if k in common
        },
    )
    return record, common


def summarize(group, data):
    x = {k: np.stack([d[k] for d in data]) for k in data[0]}
    np.savez_compressed(OUT / f"metrics_{group}.npz", **x)
    hit = x["success"]
    prior = np.cumsum(hit, axis=1) - hit > 0
    first = np.broadcast_to(np.arange(200) == 0, hit.shape)
    rows = []
    for phase, mask in dict(
        all=np.ones_like(hit),
        first=first,
        approach=~prior,
        later_approach=~prior & ~first,
        post=prior,
        tail=np.broadcast_to(np.arange(200) >= 160, hit.shape),
    ).items():
        row = dict(group=group, phase=phase, n=mask.sum())
        for k in KEYS:
            row[k] = (x[k][mask] != 0).sum()
        for k in (
            "request",
            "planned",
            "measured",
            "tracking",
            "residual",
            "reversal",
            "unfinished",
        ):
            if k in x:
                row[k] = x[k][mask].mean()
        if group == "B":
            for k in ("old", "track", "budget", "post_target", "post_track", "gap"):
                row[k + "_over"] = (x[k][mask] > L).sum()
            for k in ("outside", "outside_c", "outside_t", "outside_segment", "clipped"):
                row[k] = x[k][mask].sum()
        rows.append(row)
    return rows


def main():
    with np.load(A / "metrics/reach_shadow.npz") as f:
        archive = {k: f[k][:, 0] for k in KEYS}
    records, stages, summary = [], [], {}
    for group in ("B", "A"):
        data, rows = [], []
        for i in range(100):
            path = (
                OUT / f"{i:03}.npz"
                if group == "B"
                else A / f"trajectories/reach/{i//20}-{i:03}.npz"
            )
            with np.load(path) as f:
                r, v = episode(i, group, dict(f), archive)
            rows.append(r)
            data.append(v)
        records.extend(rows)
        stages.extend(summarize(group, data))
        summary[group] = {
            k: float(np.nanmean([r[k] for r in rows])) for k in rows[0] if k not in ("group", "row")
        }
    write("episodes.csv", records)
    write("stages.csv", stages)
    (OUT / "summary.json").write_text(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
