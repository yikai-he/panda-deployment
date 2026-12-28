"""Audit saved feedback and pairing. No simulator or control endpoint."""

import csv
import json
import numpy as np
from panda_deployment.legacy.artifacts import CubePolicy
from offline_experiments.policy_supervision.common import artifact, check, digest
from analyze import A, HERE, OUT, norm


def verify(count):
    actor_path, manifest = artifact("reach")
    actor = CubePolicy(actor_path)
    ref = HERE.parent / "franky_dynamics/results/reference01/reach.csv"
    with ref.open() as f:
        first = list(csv.DictReader(f))
    hashes = {}
    stats = dict(
        count=count,
        model=manifest["model_sha256"],
        max_ik_input_error_m=0.0,
        failed_ik=0,
        max_first_error_mm=0.0,
        max_action_error=0.0,
        second_different=0,
        max_v=0.0,
        max_a=0.0,
        max_interval_jerk=0.0,
    )
    for i in range(count):
        b = OUT / f"{i:03}.npz"
        a = A / f"trajectories/reach/{i//20}-{i:03}.npz"
        hashes[i] = dict(A=digest(a), B=digest(b))
        with np.load(b) as f, np.load(a) as orig:
            d = dict(f)
            check(d)
            assert d["row"] == i and str(d["model"]) == stats["model"]
            assert d["reset"] == json.loads(str(orig["metadata"]))["initial_seed"]
            np.testing.assert_array_equal(d["obs"][0], orig["obs"][0])
            np.testing.assert_array_equal(d["action"][0], orig["action"][0])
            stats["second_different"] += int(not np.array_equal(d["action"][1], orig["action"][1]))
        fresh = np.array([actor.act(o) for o in d["obs"]])
        path = d["path"]
        assert path.shape == (200, 12, 10)
        np.testing.assert_array_equal(d["start"][0], np.r_[d["obs"][0, :3], np.zeros(6)])
        np.testing.assert_array_equal(d["start"][1:], path[:-1, -1, 1:])
        np.testing.assert_array_equal(d["after"], path[:, -1, 1:4])
        np.testing.assert_array_equal(d["before"], d["start"][:, :3])
        np.testing.assert_array_equal(
            d["target"], d["obs"][:, :3].astype(float) + 0.1 * d["action"][:, :3].astype(float)
        )
        stats["failed_ik"] += int(d["ik_failed"].sum())
        mm = norm(d["after"][0] - d["before"][0]) * 1000
        for k, v in dict(
            max_ik_input_error_m=abs(path[:, :, 1:4] - d["sent"]).max(),
            max_action_error=abs(fresh - d["action"]).max(),
            max_first_error_mm=abs(mm - float(first[i]["default_mm"])),
            max_v=abs(path[:, :, 4:7]).max(),
            max_a=abs(path[:, :, 7:]).max(),
            max_interval_jerk=abs(
                np.diff(path[:, :, 7:].reshape(-1, 3), axis=0, prepend=np.zeros((1, 3)))
            ).max()
            * 96,
        ).items():
            stats[k] = max(stats[k], float(v))
    assert stats["max_first_error_mm"] < 1e-6 and stats["max_ik_input_error_m"] < 1e-6
    assert stats["max_action_error"] < 1e-6 and stats["second_different"] == count
    assert (
        stats["max_v"] <= 0.680001
        and stats["max_a"] <= 1.600001
        and stats["max_interval_jerk"] <= 416.001
    )
    print(stats)
    (OUT / f"audit{count}.json").write_text(json.dumps(dict(**stats, hashes=hashes), indent=2))


if __name__ == "__main__":
    import sys

    verify(int(sys.argv[1]))
