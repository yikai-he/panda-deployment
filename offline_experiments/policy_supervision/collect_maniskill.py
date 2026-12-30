"""One physical CPU scene per worker; no autoreset or actor substitution."""

import sys
import time
import numpy as np
import torch
from maniskill_parallel_rl.envs.tabletop import make
from maniskill_parallel_rl.config import ROLLOUT_SETTINGS
from maniskill_parallel_rl.contract import contract
from panda_deployment.policy_artifacts import CubePolicy
from common import CFG, OUT, artifact, dest, save, write


def scene(m):
    c = m["source_contract"]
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
    actual = contract(env)
    expected = dict(c, sim_backend="cpu")
    if actual["versions"]["torch"].split("+")[0] == c["versions"]["torch"].split("+")[0]:
        expected["versions"] = dict(c["versions"], torch=actual["versions"]["torch"])
    diff = {
        k: (actual.get(k), expected.get(k))
        for k in set(actual) | set(expected)
        if actual.get(k) != expected.get(k)
    }
    print("contract diff", diff, "banks", [(k, len(v["vectors"])) for k, v in env.bank.items()])
    if diff:
        raise ValueError("incompatible scene")
    if not (OUT / "maniskill.json").exists():
        write(OUT / "maniskill.json", actual)
    return env


@torch.no_grad()
def main():
    start = time.monotonic()
    p, m = artifact("reach")
    actor = CubePolicy(p)
    env = scene(m)
    split = CFG["split"]

    def cpu(v):
        return v[0].detach().cpu().numpy().copy()

    try:
        for i in range(CFG["rows"]):
            if i % int(sys.argv[2]) != int(sys.argv[1]):
                continue
            for seed in CFG["seed"] if "--all" in sys.argv else [i // 20]:
                if dest("reach", seed, i).exists():
                    continue
                reset = env.bank[split]["reset_seed_base"] + seed - 10000 + i
                obs, _ = env.reset(seed=[reset], options=dict(indices=np.array([i]), split=split))
                rows = []
                arm = env.agent.arm
                robot = env.agent.robot
                for _ in range(env.horizon):
                    o = cpu(obs)
                    a = actor.act(o)
                    before = cpu(arm.target)
                    q, dq = cpu(robot.get_qpos()), cpu(robot.get_qvel())
                    palm = cpu(arm.ee_pose.p)
                    obs, reward, term, trunc, info = env.step(torch.tensor(a[None]))
                    rows.append(
                        dict(
                            obs=o,
                            next=cpu(obs),
                            action=a,
                            reward=cpu(reward),
                            success=cpu(info["success"]),
                            physical=cpu(info["physical_success"]),
                            terminated=cpu(term),
                            truncated=cpu(trunc),
                            before=before,
                            after=cpu(arm.target),
                            joint=q,
                            velocity=dq,
                            palm=palm,
                            reference_q=cpu(arm._target_qpos),
                            ik_failed=cpu(arm.ik_failed),
                        )
                    )
                data = {k: np.stack([r[k] for r in rows]) for k in rows[0]}
                save("reach", seed, i, reset, data, m)
                print(seed, i, time.monotonic() - start, data["success"].any(), data["reward"].sum())
            if "--smoke" in sys.argv and i >= 4:
                break
    finally:
        env.close()


if __name__ == "__main__":
    main()
