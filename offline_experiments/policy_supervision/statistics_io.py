"""Analysis reads only committed NPZ files, never a partial archive."""

import csv
import gzip
import json
from itertools import groupby
import numpy as np
from .common import OUT, CFG, check

MET = OUT / "metrics"


def save(name, rows):
    MET.mkdir(exist_ok=True, parents=True)
    path = MET / name
    with gzip.open(path, "xt", compresslevel=2) if name.endswith(".gz") else path.open("x") as f:
        for i, row in enumerate(rows):
            if i == 0:
                writer = csv.DictWriter(f, fieldnames=row)
                writer.writeheader()
            writer.writerow(row)


def load(task, i):
    # Predefined representative across the five seeds; never select by outcome.
    path = OUT / "trajectories" / task / f"{i//20}-{i:03}.npz"
    with np.load(path) as a:
        d = dict(a)
    check(d)
    return d


def simulation(task):
    for path in sorted((OUT / "trajectories" / task).glob("*.npz")):
        with np.load(path) as a:
            d = dict(a)
        check(d)
        meta = json.loads(str(d["metadata"]))
        k = np.flatnonzero(d["success"])
        yield dict(
            task=task,
            seed=meta["evaluation_seed"],
            row=meta["row"],
            reset=meta["initial_seed"],
            success=int(len(k) > 0),
            final=int(d["success"][-1]),
            physical=int(d["physical"].any()),
            admissible=int(d["admissible"][-1]) if task == "push" else None,
            reward=float(d["reward"].sum()),
            length=len(d["reward"]),
            truncated=int(d["truncated"][-1]),
            terminated=int(d["terminated"][-1]),
            first=int(k[0] + 1) if len(k) else None,
            time=float((k[0] + 1) / meta["hz"]) if len(k) else None,
            final_mm=d["distance"][-1] * 1000,
            min_mm=d["distance"].min() * 1000,
            ik_fail=int(d["ik_failed"].sum()) if task == "reach" else None,
        )


def stats(v):
    x = np.asarray(v, dtype=float)
    x = x[np.isfinite(x)]
    names = ["mean", "sd", "min", "p5", "p25", "median", "p75", "p90", "p95", "p99", "max"]
    if not len(x):
        return dict(n=0, **dict.fromkeys(names))
    return dict(
        n=len(x),
        **dict(
            zip(
                names,
                [
                    x.mean(),
                    x.std(ddof=1) if len(x) > 1 else None,
                    *np.percentile(x, [0, 5, 25, 50, 75, 90, 95, 99, 100]),
                ],
            )
        ),
    )


def ci(v):
    x = np.asarray(v, float)
    x = x[np.isfinite(x)]
    if not len(x):
        return dict(lo=None, hi=None)
    rng = np.random.default_rng(CFG["rng"])
    y = rng.choice(x, (CFG["bootstrap"], len(x))).mean(1)
    return dict(lo=np.percentile(y, 2.5), hi=np.percentile(y, 97.5))


def longest(mask):
    return max((len(list(g)) for v, g in groupby(mask) if v), default=0)


def sim_summary(rows):
    for task in ("push", "reach"):
        group = [r for r in rows if r["task"] == task]
        reps = [r for r in group if r["seed"] == r["row"] // 20]
        for field in (
            "success",
            "final",
            "physical",
            "admissible",
            "reward",
            "length",
            "first",
            "time",
            "final_mm",
            "min_mm",
            "truncated",
            "terminated",
            "ik_fail",
        ):
            arr = [r[field] for r in reps]
            yield dict(task=task, field=field, recorded=len(group), **stats(arr), **ci(arr))
