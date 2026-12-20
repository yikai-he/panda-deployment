"""Portable per-episode storage and provenance."""

import hashlib
import json
import os
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
WORK = HERE.parents[2]
CFG = json.loads((HERE / "config.json").read_text())
OUT = HERE / "results" / os.environ.get("STUDY", "study01")


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x") as f:
        json.dump(data, f, indent=2, default=str)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def artifact(task):
    p = WORK / CFG[task]["artifact"]
    manifest = json.loads((p / "manifest.json").read_text())
    for name in ("model", "parity"):
        assert digest(p / (name + ".npz")) == manifest[name + "_sha256"]
    return p, manifest


def error(a, b):
    e = np.asarray(a, dtype=float) - b
    return dict(
        mae=np.abs(e).mean().item(),
        maximum=np.abs(e).max().item(),
        mse=(e**2).mean().item(),
        axis_mae=np.abs(e).mean(0).tolist(),
        axis_max=np.abs(e).max(0).tolist(),
        axis_mse=(e**2).mean(0).tolist(),
        n=len(e),
    )


def check(d):
    assert d["obs"].shape == d["next"].shape == (200, 39)
    assert d["action"].shape == (200, 4) and np.max(np.abs(d["action"])) <= 1
    assert all(np.isfinite(v).all() for v in d.values() if v.dtype.kind == "f")
    assert not d["terminated"].any() and not d["truncated"][:-1].any() and d["truncated"][-1]
    assert np.array_equal(d["obs"][1:], d["next"][:-1])
    assert np.array_equal(d["obs"][:, :18], d["next"][:, 18:36])
    assert np.array_equal(d["after"][:-1], d["before"][1:])


def dest(task, seed, i):
    return OUT / "trajectories" / task / f"{seed}-{i:03}.npz"


def save(task, seed, i, reset, d, manifest, folder=None):
    check(d)
    spec = CFG[task]
    a, o, n = d["action"], d["obs"], d["next"]
    norm = np.linalg.norm(a[:, :3], axis=1)
    start = 4 if task == "push" else 0
    size = 2 if task == "push" else 3
    meta = dict(
        variant=folder or task,
        **spec,
        task=manifest["environment"]["task"],
        model_sha256=manifest["model_sha256"],
        transitions=manifest["transitions"],
        training_seed=0,
        evaluation_seed=seed,
        row=i,
        initial_seed=int(reset),
        split=CFG["split"],
        horizon=len(a),
        obs_dim=39,
        action_dim=4,
        environment=manifest["environment"],
    )
    d.update(
        metadata=np.array(json.dumps(meta)),
        step=np.arange(200),
        seconds=np.arange(200) / spec["hz"],
        goal=o[:, 36:],
        tcp=o[:, :3],
        object_position=o[:, 4:7],
        object_xyzw=o[:, 7:11],
        opening_ratio=o[:, 3],
        distance=np.linalg.norm(n[:, start : start + size] - n[:, 36 : 36 + size], axis=1),
        xyz=a[:, :3],
        gripper=a[:, 3],
        norm=norm,
        requested=a[:, :3] * spec["scale"],
        requested_norm=norm * spec["scale"],
        adapted=d["after"] - d["before"],
        displacement=n[:, :3] - o[:, :3],
        direction=a[:, :3] / np.maximum(norm[:, None], 1e-12),
        direction_valid=norm > 1e-8,
        previous=a[:-1],
        difference=np.diff(a, axis=0),
    )
    path = dest(folder or task, seed, i)
    path.parent.mkdir(exist_ok=True, parents=True)
    tmp = path.with_suffix(".partial")
    with tmp.open("wb") as f:
        np.savez_compressed(f, **d)
    os.link(tmp, path)
    tmp.unlink()
