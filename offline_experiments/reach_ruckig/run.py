"""Phase 4C. CPU PhysX only. Run from repository root with PYTHONPATH set."""

import csv
import os
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import torch
from maniskill_parallel_rl.controllers.cartesian import pad_points
from maniskill_parallel_rl.envs.tabletop import make
from maniskill_parallel_rl.config import ROLLOUT_SETTINGS
from maniskill_parallel_rl.contract import contract
from panda_deployment.legacy.artifacts import CubePolicy
from offline_experiments.policy_supervision.common import artifact, check

HERE = Path(__file__).resolve().parent
A = HERE.parent / "policy_supervision/results/study01"
REF = HERE.parent / "franky_dynamics/results/reference01/reach.csv"
OUT = HERE / "results"


def cpu(x):
    return x[0].detach().numpy().copy()


class Bridge:
    """Replace only this scene's arm input. Gripper stays on env.step's action."""

    def __init__(self, arm):
        self.arm = arm
        self.drive = arm.set_action
        assert arm.reference == "measured" and arm.scale == 0.1 and not arm.config.interpolate
        arm.set_action = self.begin
        arm.before_simulation_step = self.substep

    def begin(self, action):
        self.sent, self.failures = [], []

    def substep(self):
        point = self.points[len(self.sent)]
        tcp = pad_points(self.arm.pads).mean(1)
        self.drive((point - tcp) / self.arm.scale)
        self.sent.append(cpu(self.arm.target))
        self.failures.append(cpu(self.arm.ik_failed))


def episode(env, actor, bridge, proc, i, model, ref):
    seed = i // 20
    reset = env.bank["test"]["reset_seed_base"] + seed - 10000 + i
    obs, _ = env.reset(seed=[reset], options=dict(indices=np.array([i]), split="test"))
    with np.load(A / f"trajectories/reach/{seed}-{i:03}.npz") as baseline:
        meta = json.loads(str(baseline["metadata"]))
        assert meta["initial_seed"] == reset and model == meta["model_sha256"]
        np.testing.assert_array_equal(cpu(obs), baseline["obs"][0])
        first = baseline["action"][0]
    state = np.r_[cpu(obs)[:3].astype(float), np.zeros(6)]
    print(200, *state[:3], file=proc.stdin, flush=True)
    rows = []
    for k in range(200):
        o = cpu(obs)
        a = actor.act(o)
        if k == 0:
            np.testing.assert_array_equal(a, first)
        target = o[:3].astype(float) + 0.1 * a[:3].astype(float)
        print(*target, file=proc.stdin, flush=True)
        path = np.array([np.fromstring(proc.stdout.readline(), sep=" ") for _ in range(12)])
        assert path.shape == (12, 10) and np.isfinite(path).all()
        bridge.points = torch.tensor(path[:, 1:4], dtype=obs.dtype)
        obs, reward, term, trunc, info = env.step(torch.tensor(a[None]))
        assert len(bridge.sent) == 12
        rows.append(
            dict(
                obs=o,
                action=a,
                target=target,
                start=state,
                before=state[:3],
                after=path[-1, 1:4],
                path=path,
                sent=bridge.sent,
                ik_failed=bridge.failures,
                next=cpu(obs),
                reward=cpu(reward),
                success=cpu(info["success"]),
                physical=cpu(info["physical_success"]),
                terminated=cpu(term),
                truncated=cpu(trunc),
            )
        )
        state = path[-1, 1:]
    d = {key: np.stack([r[key] for r in rows]) for key in rows[0]}
    check(d)
    np.testing.assert_array_equal(d["start"][1:], d["path"][:-1, -1, 1:])
    d["distance"] = np.linalg.norm(d["next"][:, :3] - d["next"][:, 36:], axis=1)
    np.testing.assert_array_equal(d["success"], d["distance"] <= 0.05)
    mm = np.linalg.norm(d["after"][0] - d["before"][0]) * 1000
    assert int(ref["row"]) == i and abs(mm - float(ref["default_mm"])) < 1e-6
    err = np.abs(d["sent"] - d["path"][:, :, 1:4]).max()
    assert err < 1e-6, err
    temp = OUT / f".{i:03}.npz"
    np.savez_compressed(temp, row=i, reset=reset, model=model, **d)
    temp.replace(OUT / f"{i:03}.npz")
    print(
        i,
        "hits",
        d["success"].sum(),
        "end_mm",
        round(d["distance"][-1] * 1000, 3),
        "IK_fail",
        d["ik_failed"].sum(),
        "max_err",
        err,
        "seconds",
        round(time.monotonic() - BEGIN, 2),
        flush=True,
    )


@torch.no_grad()
def main(binary, start, stop, stride=1):
    OUT.mkdir(exist_ok=True)
    p, manifest = artifact("reach")
    actor = CubePolicy(p)
    c = json.loads((A / "maniskill.json").read_text())
    env = make(
        c["task"],
        reward_version=c["reward"],
        object_variant=c["object_variant"],
        backend="cpu",
        num_envs=1,
        render_backend="none",
        render_mode=None,
        **{k: c[k] for k in ROLLOUT_SETTINGS},
    )
    try:
        assert json.loads(json.dumps(contract(env))) == c
        bridge = Bridge(env.agent.arm)
        with REF.open() as f:
            refs = list(csv.DictReader(f))
        with subprocess.Popen(
            [binary], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
        ) as proc:
            for i in range(start, stop, stride):
                if not (OUT / f"{i:03}.npz").exists():
                    episode(env, actor, bridge, proc, i, manifest["model_sha256"], refs[i])
            proc.stdin.close()
            assert proc.wait() == 0
    finally:
        if "bridge" in locals():
            del bridge.arm.set_action, bridge.arm.before_simulation_step
        env.close()


if __name__ == "__main__":
    BEGIN = time.monotonic()
    main(sys.argv[1], *map(int, sys.argv[2:]))
    # SAPIEN can fault during interpreter teardown. All files, pipe and env
    # are closed above. Only bypass native finalizers on normal completion.
    print("closed", flush=True)
    os._exit(0)
