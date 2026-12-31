"""Read the Phase 4C archive only. No controller, policy or simulator imports."""
import argparse
import csv
from itertools import groupby
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from panda_deployment.diagnostics import configuration_summary
from offline_experiments.motion import load_offline


def runs(mask):
    return [sum(1 for _ in run) for row in mask for active, run in groupby(row) if active]


def main():
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--limits", type=Path, help="offline reference or position_limits overrides")
    limits = load_offline(parser.parse_args().limits)
    print(json.dumps(configuration_summary(limits, "offline"), allow_nan=False))
    with (root / "results/episodes.csv").open() as f:
        rows = {int(r["row"]): r for r in csv.DictReader(f) if r["group"] == "B"}
    with np.load(root / "results/metrics_B.npz") as archive:
        d = {k: archive[k] for k in ("success", "start_distance", "distance", "track", "old",
                                    "post_track", "post_target", "outside", "measured", "clipped")}
    hit = d["success"]
    assert hit.shape == (100, 200) and hit.any(axis=1).all() and not d["clipped"].any()
    first = hit.argmax(axis=1)[:, None] + 1
    np.testing.assert_array_equal(first[:, 0], [int(rows[i]["first"]) for i in range(len(rows))])
    steps = np.arange(1, 201)
    np.testing.assert_allclose(d["old"][:, 1:], d["post_target"][:, :-1])
    np.testing.assert_allclose(d["track"][:, 1:], d["post_track"][:, :-1])
    phases = dict(before=steps < first, first=steps == first, after=steps > first,
                  approach=(steps < first) & (d["distance"] < d["start_distance"]))
    errors = dict(tracking=d["post_track"], target=d["post_target"])
    masks = {k: e > getattr(limits, k + "_error_limit_m") for k, e in errors.items()}
    both = masks["tracking"] & masks["target"]
    union = masks["tracking"] | masks["target"]
    # Admission and supervision observe the same M,C at the shared boundary.
    print("archived initial workspace failures", d["outside"][:, 0].sum())
    print("initial tracking failures", (d["track"][:, 0] > limits.tracking_error_limit_m).sum())
    print("first stops at step 1 (tracking first, target second)",
          masks["tracking"][:, 0].sum(), (union[:, 0] & ~masks["tracking"][:, 0]).sum())
    for name, phase in phases.items():
        print(name, "samples, tracking, target, both, either",
              *(int((phase & m).sum()) for m in (True, *masks.values(), both, union)))
    for name, mask in dict(**masks, either=union).items():
        spans = runs(mask)
        print(name, "samples, runs, total_s, longest_s, after_scenes",
              mask.sum(), len(spans), sum(spans)/8, max(spans, default=0)/8, (mask & phases["after"]).any(axis=1).sum())
        if name in errors:
            e = errors[name] * 1000
            growth = np.diff(e, axis=1) > 0
            sustained = np.logical_and.reduce([growth[:, j:j+196] for j in range(4)]) & (e[:, 4:] - e[:, :-4] > .5)
            print("peak_mm, growing windows, growing above, growing after, decreasing above",
                  e.max(), sustained.sum(), (sustained & mask[:, 4:]).sum(),
                  (sustained & phases["after"][:, 4:]).sum(), ((np.diff(e) < 0) & mask[:, 1:]).sum())
    for i in (51, 16, 27, 99):
        r = rows[i]
        with np.load(root / "results" / f"{i:03}.npz") as f:
            delta = f["next"][:, :3].astype(float) - f["obs"][:, :3]
        reverse = (delta[1:] * delta[:-1]).sum(axis=1) < 0
        moving = d["measured"][i] > .5
        print(i, "final_mm, tail path_mm, action reversals, TCP reversals, tail peaks_mm, post-hit exceedances",
              r["final_mm"], r["tail_path_mm"], r["tail_reversals"],
              (reverse & moving[1:] & moving[:-1])[-40:].sum(),
              *(e[i, -40:].max()*1000 for e in errors.values()),
              *((mask[i] & phases["after"][i]).sum() for mask in masks.values()))


if __name__ == "__main__":
    main()
