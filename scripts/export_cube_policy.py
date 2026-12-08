#!/usr/bin/env python3
"""Export a trained Panda cube SAC actor and verify against native CPU inference."""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from panda_deployment.perception.transforms import rotation_xyzw
from panda_deployment.policy import (
    CONTROLLER,
    FORMAT,
    PARITY_TOLERANCE,
    CubePolicy,
    evaluate_mean,
    load_mean_layers,
    sha256_file,
    verify_native_contract,
)


def parity_observations(rotation) -> tuple[np.ndarray, float]:
    rng = np.random.default_rng(108)
    count = 64
    current = np.zeros((count, 18), dtype=np.float32)
    current[:, :3] = rng.uniform((-0.15, 0.4, 0.02), (0.15, 0.85, 0.30), (count, 3))
    current[:, 3] = rng.uniform(0, 1, count)
    current[:, 4:7] = rng.uniform((-0.12, 0.55, 0.02), (0.12, 0.82, 0.035), (count, 3))
    rotvec = rng.normal(size=(count, 3)).astype(np.float32)
    rotvec[:4] = [[0, 0, 0], [0, 0, np.pi / 2], [np.pi, 0, 0], [0, -2.7, 0]]
    matrices = rotation.from_rotvec(rotvec).as_matrix()
    native_quaternions = np.asarray(rotation.from_matrix(matrices).as_quat())
    current[:, 7:11] = np.stack([rotation_xyzw(R) for R in np.asarray(matrices)])
    quaternion_error = float(np.max(np.abs(current[:, 7:11] - native_quaternions)))
    previous = current[np.maximum(np.arange(count) - 1, 0)]
    goal = np.tile(np.array([0, 0.80, 0.02], dtype=np.float32), (count, 1))
    return np.concatenate((current, previous, goal), axis=1), quaternion_error


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True, help="directory with original manifest.json and actor.msgpack")
    parser.add_argument("--output", type=Path, required=True, help="new directory for deployable artifact")
    args = parser.parse_args()
    args.output = args.output.resolve()
    if args.output.exists() or args.output.is_symlink():
        parser.error("--output must be a new directory")

    import flax
    import jax
    import torch
    from jax.scipy.spatial.transform import Rotation
    from mjx_parallel_rl.actor import greedy, load_actor

    original = args.checkpoint / "manifest.json"
    native = json.loads(original.read_text(encoding="utf-8"))
    environment = native["config"]["environment"]
    verify_native_contract(native["actor_contract"], environment)
    provenance = native["provenance"]
    simulation = provenance["environment_contract"]
    if (simulation["controller"] != CONTROLLER or simulation["policy_hz"] != 20
            or simulation["task"] != environment["task"]):
        raise ValueError("checkpoint provenance disagrees with the verified training controller and task")
    cpu = jax.devices("cpu")[0]
    with jax.default_device(cpu):
        actor, params = load_actor(args.checkpoint, native, cpu)
        observations, quaternion_error = parity_observations(Rotation)
        reference = np.asarray(greedy(actor, params, observations))
    if quaternion_error > 1e-6 or not np.isfinite(reference).all():
        raise ValueError("native quaternion or action reference failed validation")
    weights = {}
    for i in range(3):
        layer = params["params"][f"Dense_{i}"]
        weights[f"weight{i}"] = np.ascontiguousarray(np.asarray(layer["kernel"]).T)
        weights[f"bias{i}"] = np.asarray(layer["bias"])

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.output.parent) as temp:
        staging = Path(temp) / "artifact"
        staging.mkdir()
        model = staging / "model.npz"
        np.savez(model, **weights)
        layers = load_mean_layers(model, torch)
        deployed = np.stack([evaluate_mean(torch, layers, obs) for obs in observations])
        error = np.abs(reference - deployed)
        parity = {"samples": len(observations), "task_id": None, "tolerance": PARITY_TOLERANCE,
                  "max_abs_error": float(error.max()), "mean_abs_error": float(error.mean()),
                  "quaternion_max_abs_error": quaternion_error,
                  "jax": jax.__version__, "flax": flax.__version__, "torch": torch.__version__}
        if parity["max_abs_error"] > PARITY_TOLERANCE:
            raise ValueError(f"native/deployment policy parity failed: {parity}")
        np.savez(staging / "parity.npz", observations=observations, native_actions=reference)
        manifest = {"format": FORMAT, "inference": "tanh_mean", "environment": environment,
                    "controller": CONTROLLER, "policy_hz": simulation["policy_hz"],
                    "source_contract": native["actor_contract"], "source_git_sha": provenance["git"]["sha"],
                    "source_checkpoint": args.checkpoint.name, "transitions": native["transitions"],
                    "training": {key: native["config"][key] for key in ("experiment", "sac", "training")},
                    "source_actor_sha256": native["hashes"]["actor.msgpack"],
                    "source_manifest_sha256": sha256_file(original), "model_sha256": sha256_file(model),
                    "parity_sha256": sha256_file(staging / "parity.npz"), "evaluation": native["evaluation"],
                    "parity": parity}
        (staging / "manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        CubePolicy(staging)
        staging.rename(args.output)
    print(json.dumps(parity, indent=2))


if __name__ == "__main__":
    main()
