"""Audit saved feedback, pairing, timing and first physically eligible finish."""

import json
from pathlib import Path
import sys
import numpy as np
from offline_experiments.policy_supervision.common import artifact, digest
from panda_deployment.legacy.artifacts import CubePolicy

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "results"
B = ROOT.parent / "reach_ruckig/results"
A = ROOT.parent / "policy_supervision/results/study01/trajectories/reach"
cfg = json.loads((OUT / "config.json").read_text())


def verify(count):
    audit = json.loads((B / "audit100.json").read_text())
    actor_path, manifest = artifact("reach")
    assert manifest["model_sha256"] == audit["model"]
    actor = CubePolicy(actor_path)
    stats = dict(
        count=count, model=audit["model"], decisions=0, ticks=0, failures=0, hashes={}
    )
    for i in range(count):
        files = [
            A / f"{i//20}-{i:03}.npz",
            B / f"{i:03}.npz",
            OUT / f"trajectories/{i:03}.npz",
        ]
        h = dict(zip("ABC", map(digest, files)))
        assert all(h[g] == audit["hashes"][str(i)][g] for g in "AB")
        stats["hashes"][i] = h
        with np.load(files[2]) as data:
            d = dict(data)
        o, n, a = d["obs"], d["next"], d["action"]
        assert str(d["model"]) == audit["model"] and d["row"] == i
        with np.load(files[1]) as b:
            assert d["reset"] == b["reset"]
            np.testing.assert_array_equal(o[0], b["obs"][0])
            np.testing.assert_array_equal(a[0], b["action"][0])
        assert o.shape == (len(a), 39) and a.shape[1] == 4
        np.testing.assert_array_equal(a, [actor.act(x) for x in o])
        np.testing.assert_array_equal(o[1:], n[:-1])
        np.testing.assert_array_equal(n[:, 18:36], o[:, :18])
        np.testing.assert_array_equal(o[0, 18:36], o[0, :18])
        np.testing.assert_allclose(
            d["target"],
            np.clip(
                o[:, :3].astype(float) + 0.1 * a[:, :3].astype(float),
                [-0.5, 0.35, 0.019],
                [0.5, 1, 0.5],
            ),
            atol=1e-10,
        )
        s, e = d["start_tick"], d["end_tick"]
        assert np.array_equal(s, np.r_[0, e[:-1]]) and e[-1] == len(d["tcp"])
        assert len(a) <= 200 and e[-1] <= cfg["episode_s"] * 96
        assert np.array_equal(d["motion"], np.repeat(np.arange(len(a)), e - s))
        np.testing.assert_array_equal(n[:, :3], d["tcp"][e - 1])
        np.testing.assert_array_equal(d["observation_timestamp"], s / 96)
        np.testing.assert_array_equal(
            d["previous_observation_timestamp"], np.r_[0, s[:-1]] / 96
        )
        np.testing.assert_allclose(
            d["observation_history_interval_s"], np.diff(s, prepend=0) / 96
        )
        np.testing.assert_allclose(d["sent"], d["path"][:, 1:4], atol=1e-6)
        np.testing.assert_allclose(
            d["velocity"], np.diff(np.vstack([o[0, :3], d["tcp"]]), axis=0) * 96
        )
        np.testing.assert_allclose(
            d["residual"], np.linalg.norm(d["tcp"] - d["target"][d["motion"]], axis=1)
        )
        assert np.all(d["status"][:-1] == "motion_completed")
        for l, r, status in zip(s, e, d["status"]):
            sl = slice(l, r)
            done = np.arange(1, r - l + 1) >= np.ceil(d["path"][l, 0] * 96)
            assert np.array_equal(d["finished"][sl], done)
            ok = (
                done
                & (d["residual"][sl] <= cfg["residual_m"])
                & ~d["ik_failed"][sl]
                & (abs(d["arm_velocity"][sl]).max(1) <= cfg["arm_qvel_rad_s"])
                & (np.linalg.norm(d["velocity"][sl], axis=1) <= cfg["speed_m_s"])
            )
            k = cfg["stable_ticks"]
            hits = np.where(np.convolve(ok.astype(int), np.ones(k), mode="full") == k)[
                0
            ]
            assert hits.tolist() == (
                [r - l - 1] if status == "motion_completed" else []
            )
        stats["decisions"] += len(a)
        stats["ticks"] += len(d["tcp"])
        stats["failures"] += int(d["ik_failed"].sum())
    assert stats["ticks"] != stats["decisions"] * 12
    (OUT / f"audit{count}.json").write_text(json.dumps(stats, indent=2) + "\n")
    print({k: v for k, v in stats.items() if k != "hashes"})


if __name__ == "__main__":
    verify(int(sys.argv[1]))
