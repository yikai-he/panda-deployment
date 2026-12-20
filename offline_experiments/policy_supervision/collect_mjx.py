"""Original historical MJX environment. The observation key is unused in the fixed reset bank."""

import hashlib
import json
import sys
import time
import zipfile
import jax
import jax.numpy as jnp
import numpy as np
from flax.serialization import msgpack_restore
from mjx_parallel_rl.actor import Actor, greedy
from mjx_parallel_rl.panda.push_cube import PandaPushCube
from common import CFG, OUT, WORK, artifact, dest, error, save, write


def main():
    start = time.monotonic()
    p, m = artifact("push")
    path = next((WORK / "mjx-parallel-rl/runs").glob("*m0swudtq*zip"))
    with zipfile.ZipFile(path) as z:
        key = next(k for k in z.namelist() if "push-cube" in k and k.endswith("1000448/actor.msgpack"))
        actor_bytes = z.read(key)
        info = z.read(key.replace("actor.msgpack", "manifest.json"))
    assert hashlib.sha256(actor_bytes).hexdigest() == m["source_actor_sha256"]
    assert hashlib.sha256(info).hexdigest() == m["source_manifest_sha256"]
    assert json.loads(info)["config"]["environment"] == m["environment"]
    actor = Actor((256, 256))
    params = msgpack_restore(actor_bytes)
    x = np.load(p / "parity.npz")
    comparison = error(greedy(actor, params, x["observations"]), np.load(OUT / "push_npz.npy"))
    print(jax.devices(), comparison)
    assert comparison["maximum"] < 1e-5
    env = PandaPushCube(horizon=200, clock="policy20", capacity=24, action_scale=0.005)
    if not (OUT / "mjx.json").exists():
        write(
            OUT / "mjx.json",
            dict(
                checkpoint=json.loads(info),
                contract=env.contract,
                comparison=comparison,
                diagnostics=env.diagnostic_fields,
                device=str(jax.devices()),
            ),
        )
    split = CFG["split"]
    adapted = "--adapt" in sys.argv
    folder = "push_adapted" if adapted else "push"
    assert all(
        env.contract[k] == v for k, v in json.loads(info)["provenance"]["environment_contract"].items()
    )

    def rollout(row, warm, key):
        initial = env.reset_to(key, row, warm)

        def step(s, _):
            raw = actor.apply(params, s.obs)[0]
            a = jnp.tanh(raw)
            # Same world XYZ, held gripper mapping and original target integrator.
            # Only translate the deployment norm cap to normalized env action units.
            u = a
            if adapted:
                radius = 0.010 / (jnp.sqrt(3.0) * 20 * 0.005)
                u = a.at[:3].set(
                    a[:3] * jnp.minimum(1.0, radius / jnp.maximum(jnp.linalg.norm(a[:3]), 1e-12))
                )
            t = env.step(s, u)
            return t, dict(
                obs=s.obs,
                next=t.obs,
                raw=raw,
                action=a,
                env_action=u,
                reward=t.reward,
                success=t.success,
                physical=t.physical_success,
                admissible=env.admissible(t),
                terminated=t.terminated,
                truncated=t.truncated,
                before=s.target,
                after=t.target,
                joint=s.data.qpos,
                velocity=s.data.qvel,
                reference_q=t.reference_q,
                contact=t.task_data,
            )

        return jax.lax.scan(step, initial, None, length=200)[1]

    run = jax.jit(jax.vmap(rollout))
    for seed in CFG["seed"]:
        seeds = env.reset_seeds(split, 100, seed)
        keys = env.evaluation_keys(split, 100, seed)
        # One full pass stratified across five evaluation seeds before subsequent passes.
        for i in range(0, 100, 5):
            if (i // 20) != seed and "--all" not in sys.argv:
                continue
            if all(dest(folder, seed, k).exists() for k in range(i, i + 5)):
                continue
            sl = slice(i, i + 5)
            data = jax.device_get(run(env.pools[split][sl], env.warmstarts[split][sl], keys[sl]))
            for j in range(5):
                if not dest(folder, seed, i + j).exists():
                    save(
                        "push", seed, i + j, seeds[i + j], {k: v[j] for k, v in data.items()}, m, folder
                    )
            print(seed, i, time.monotonic() - start, data["success"].any(1), data["reward"].sum(1))
            if "--smoke" in sys.argv:
                return


if __name__ == "__main__":
    main()
