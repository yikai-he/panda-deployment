"""One finite Ruckig motion per real actor call, CPU PhysX only."""

import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import torch
from maniskill_parallel_rl.controllers.cartesian import LOW, HIGH, pad_points
from offline_experiments.reach_ruckig import run as base

OUT = Path(__file__).resolve().parent / "results"
CFG = json.loads((OUT / "config.json").read_text())
HZ = CFG["physics_hz"]


def plan(proc, origin, target):
    # Every previous plan ended at rest. Retain its absolute endpoint.
    print(1, *origin, *target, file=proc.stdin, flush=True)
    count = int(proc.stdout.readline())
    path = np.fromstring(
        " ".join(proc.stdout.readline() for _ in range(count)), sep=" "
    ).reshape(count, 10)
    assert np.isfinite(path).all() and count == max(1, int(np.ceil(HZ * path[0, 0])))
    assert np.max(np.abs(path[-1, 1:] - np.r_[target, np.zeros(6)])) < 1e-7
    return path


def episode(env, actor, bridge, proc, i, model, file):
    begin = time.monotonic()
    reset = env.bank["test"]["reset_seed_base"] + i // 20 - 10000 + i
    obs, _ = env.reset(seed=[reset], options=dict(indices=np.array([i]), split="test"))
    with np.load(base.OUT / f"{i:03}.npz") as old:
        assert reset == old["reset"] and model == str(old["model"])
        np.testing.assert_array_equal(base.cpu(obs), old["obs"][0])
        first = old["action"][0]
        prefix = old["path"][0]
    origin = base.cpu(obs)[:3].astype(float)
    steps, ticks = [], []
    prev_time = 0.0
    for k in range(CFG["max_decisions"]):
        start = len(ticks)
        o = base.cpu(env.get_obs())
        assert np.array_equal(o[18:36], steps[-1]["obs"][:18] if k else o[:18])
        a = actor.act(o)
        target = np.clip(o[:3].astype(float) + 0.1 * a[:3].astype(float), LOW, HIGH)
        path = plan(proc, origin, target)
        if not k:
            np.testing.assert_array_equal(first, a)
            np.testing.assert_allclose(prefix, path[:12], atol=1e-10)
        # ManiSkill BaseEnv._step_action CPU hooks, variable number of substeps.
        env.previous.copy_(env.frame())
        env.agent.set_action(torch.tensor(a[None]))
        env._before_control_step()
        limit = min(int(HZ * CFG["motion_s"]), int(HZ * CFG["episode_s"]) - start)
        points = np.minimum(np.arange(limit), len(path) - 1)
        bridge.points = torch.tensor(path[points, 1:4], dtype=obs.dtype)
        last = o[:3].astype(float)
        stable = 0
        status = "motion_timeout"
        for j, p in enumerate(points):
            env.agent.before_simulation_step()
            env._before_simulation_step()
            env.scene.step()
            env._after_simulation_step()
            tcp = base.cpu(pad_points(bridge.arm.pads).mean(1)).astype(float)
            qvel = base.cpu(bridge.arm.articulation.get_qvel())[
                bridge.arm.active_joint_indices
            ]
            v = (tcp - last) * HZ
            last = tcp
            residual = np.linalg.norm(tcp - target)
            finished = j + 1 >= len(path)
            quiet = (
                np.linalg.norm(v) <= CFG["speed_m_s"]
                and abs(qvel).max() <= CFG["arm_qvel_rad_s"]
            )
            good = (
                finished
                and quiet
                and residual <= CFG["residual_m"]
                and not bridge.failures[-1]
            )
            stable = stable + 1 if good else 0
            ticks.append(
                dict(
                    tcp=tcp,
                    velocity=v,
                    arm_velocity=qvel,
                    path=path[p],
                    sent=bridge.sent[-1],
                    ik_failed=bridge.failures[-1],
                    finished=finished,
                    stationary=quiet,
                    residual=residual,
                    motion=k,
                )
            )
            if stable >= CFG["stable_ticks"]:
                status = "motion_completed"
                break
        env._after_control_step()
        if status != "motion_completed":
            if limit < int(HZ * CFG["motion_s"]):
                status = "episode_time_limit"
            elif finished and residual > CFG["residual_m"]:
                status = "motion_not_converged"
        end = base.cpu(env.get_obs())
        np.testing.assert_array_equal(end[:3], last)
        hit = bool(base.cpu(env.evaluate()["success"]))
        steps.append(
            dict(
                obs=o,
                action=a,
                target=target,
                before=origin,
                next=end,
                success=hit,
                start_tick=start,
                end_tick=len(ticks),
                status=status,
                observation_timestamp=start / HZ,
                previous_observation_timestamp=prev_time,
                observation_history_interval_s=start / HZ - prev_time,
            )
        )
        prev_time = start / HZ
        origin = path[-1, 1:4]
        if status != "motion_completed" or len(ticks) >= HZ * CFG["episode_s"]:
            break
    data = {
        key: np.stack([r[key] for r in rows])
        for rows in (steps, ticks)
        for key in rows[0]
    }
    data["distance"] = np.linalg.norm(
        data["next"][:, :3] - data["next"][:, 36:], axis=1
    )
    np.testing.assert_array_equal(data["distance"] <= CFG["success_m"], data["success"])
    tmp = file.with_suffix(".tmp.npz")
    elapsed = time.monotonic() - begin
    np.savez_compressed(tmp, row=i, reset=reset, model=model, wall_s=elapsed, **data)
    tmp.replace(file)
    print(i, status, len(steps), len(ticks), round(elapsed, 2), flush=True)


@torch.no_grad()
def main(binary, start, stop, stride=1):
    path, manifest = base.artifact("reach")
    actor = base.CubePolicy(path)
    c = json.loads((base.A / "maniskill.json").read_text())
    env = base.make(
        c["task"],
        reward_version=c["reward"],
        object_variant=c["object_variant"],
        backend="cpu",
        num_envs=1,
        render_backend="none",
        render_mode=None,
        **{k: c[k] for k in base.ROLLOUT_SETTINGS},
    )
    try:
        assert json.loads(json.dumps(base.contract(env))) == c
        assert env._sim_freq == HZ == 96 and env._sim_steps_per_control == 12
        bridge = base.Bridge(env.agent.arm)
        with subprocess.Popen(
            [binary], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
        ) as proc:
            try:
                for i in range(start, stop, stride):
                    file = OUT / "trajectories" / f"{i:03}.npz"
                    if not file.exists():
                        episode(
                            env, actor, bridge, proc, i, manifest["model_sha256"], file
                        )
            finally:
                proc.stdin.close()
            assert proc.wait() == 0
    finally:
        if "bridge" in locals():
            del bridge.arm.set_action, bridge.arm.before_simulation_step
        env.close()


if __name__ == "__main__":
    main(sys.argv[1], *map(int, sys.argv[2:]))
    print("closed", flush=True)
    os._exit(0)
