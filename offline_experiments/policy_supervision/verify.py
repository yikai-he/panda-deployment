"""Recheck immutable artifacts, episode identity, parity and original simulator contracts."""

import json
import numpy as np
from .common import OUT, CFG, artifact, error, check, write, digest
from .statistics_io import load
from panda_deployment.policy_artifacts import CubePolicy


def verify(task):
    path, m = artifact(task)
    actor = CubePolicy(path)
    refs = []
    predicted = []
    stats = []
    for i in range(CFG["rows"]):
        d = load(task, i)
        refs.extend(d["action"])
        predicted.extend(actor.act(o) for o in d["obs"])
        scale = CFG[task]["scale"]
        start = d["tcp"] if task == "reach" else d["before"]
        expected = np.clip(start + scale * d["xyz"], [-0.5, 0.35, 0.019], [0.5, 1.0, 0.5])
        stats.append(np.max(abs(expected - d["after"])))
    err = error(predicted, np.array(refs))
    err["above_1e-5"] = int((np.abs(np.array(refs) - predicted) > 1e-5).sum())
    err["target_max_abs_m"] = float(max(stats))
    return err


def audit(task):
    files = sorted((OUT / "trajectories" / task).glob("*.npz"))
    manifest = []
    for i in range(CFG["rows"]):
        same = [f for f in files if int(f.stem.split("-")[1]) == i]
        assert len(same) == 5
        a = load(task, i)
        for f in same:
            with np.load(f) as z:
                b = dict(z)
            check(b)
            m = json.loads(str(b["metadata"]))
            assert m["row"] == i and m["evaluation_seed"] == int(f.stem.split("-")[0])
            assert all(
                np.array_equal(a[k], b[k])
                for k in ("obs", "next", "action", "success", "reward", "after", "before")
            )
            manifest.append(dict(file=str(f.relative_to(OUT)), sha256=digest(f)))
    return manifest


if __name__ == "__main__":
    import sys

    if "--parity" in sys.argv:
        info = {task: verify(task) for task in ("push", "reach")}
        print(info)
        write(OUT / "parity_results.json", info)
    else:
        write(OUT / "trajectory_hashes.json", {t: audit(t) for t in ("push", "reach")})
