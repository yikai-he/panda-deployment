#!/usr/bin/env python3
"""Export an MJX Push Cube or ManiSkill Reach actor with native CPU parity."""

from __future__ import annotations

import argparse
import json
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from panda_deployment.control_protocol import LAB_REACH_TASK
from panda_deployment.perception.transforms import rotation_xyzw
from panda_deployment.policy import evaluate_mean
from panda_deployment.legacy.artifacts import (
    CONTROLLER,
    FORMAT,
    PARITY_TOLERANCE,
    REACH_CONTROLLER,
    CubePolicy,
    load_mean_layers,
    reach_environment,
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


def mjx_export(checkpoint: Path):
    import flax
    import jax
    from jax.scipy.spatial.transform import Rotation
    from mjx_parallel_rl.actor import greedy, load_actor

    original = checkpoint / "manifest.json"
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
        actor, params = load_actor(checkpoint, native, cpu)
        observations, quaternion_error = parity_observations(Rotation)
        reference = np.asarray(greedy(actor, params, observations))
    if quaternion_error > 1e-6 or not np.isfinite(reference).all():
        raise ValueError("native quaternion or action reference failed validation")
    weights = {}
    for i in range(3):
        layer = params["params"][f"Dense_{i}"]
        weights[f"weight{i}"] = np.ascontiguousarray(np.asarray(layer["kernel"]).T)
        weights[f"bias{i}"] = np.asarray(layer["bias"])
    manifest = {"environment": environment, "controller": CONTROLLER, "policy_hz": simulation["policy_hz"],
                "source_contract": native["actor_contract"], "source_git_sha": provenance["git"]["sha"],
                "source_checkpoint": checkpoint.name, "transitions": native["transitions"],
                "training": {key: native["config"][key] for key in ("experiment", "sac", "training")},
                "source_actor_sha256": native["hashes"]["actor.msgpack"],
                "source_manifest_sha256": sha256_file(original), "evaluation": native["evaluation"]}
    parity = {"quaternion_max_abs_error": quaternion_error, "jax": jax.__version__, "flax": flax.__version__}
    return manifest, weights, observations, reference, parity


def reach_parity_observations(torch, contract: dict, trajectory: Path | None) -> tuple[np.ndarray, int]:
    import maniskill_parallel_rl
    from maniskill_parallel_rl.observations import current_frame

    if contract.get("schema") == "lab-v3":
        import hashlib
        from maniskill_parallel_rl.lab_v3 import scenes
        from maniskill_parallel_rl.real_layout import world

        _, bank = scenes("reach")
        if hashlib.sha256(json.dumps(bank, sort_keys=True).encode()).hexdigest() != contract["bank_sha256"]:
            raise ValueError("lab-v3 parity bank disagrees with checkpoint")
        rows = np.array([[*world(r["object_initial_xyz_base"]), *r["goal_xyz_world"]]
                         for split in ("train", "development") for r in bank[split]["vectors"]], dtype=np.float32)
    else:
        bank_path = Path(maniskill_parallel_rl.__file__).parent / "assets" / "reach_banks.json"
        if sha256_file(bank_path) != contract["raw_bank_sha256"]:
            raise ValueError("Reach parity bank disagrees with checkpoint")
        bank = json.loads(bank_path.read_text(encoding="utf-8"))
        rows = np.array(bank["development"]["vectors"] + bank["train"]["vectors"][:14], dtype=np.float32)
    centers = np.linspace([-.08, .50, .08], [.08, .86, .31], len(rows), dtype=np.float32)
    pads = np.repeat(centers[:, None, :], 2, axis=1)
    width = np.linspace(0, .085, len(rows), dtype=np.float32)
    pads[:, 0, 0] -= width / 2
    pads[:, 1, 0] += width / 2
    angles = np.linspace(-np.pi, np.pi, len(rows), dtype=np.float32)
    quat_wxyz = np.zeros((len(rows), 4), dtype=np.float32)
    quat_wxyz[:, 0], quat_wxyz[:, 3] = np.cos(angles / 2), np.sin(angles / 2)
    quat_wxyz[::4] = [1, 0, 0, 0]
    current = current_frame(torch.from_numpy(pads), torch.from_numpy(rows[:, :3]),
                            torch.from_numpy(quat_wxyz)).numpy()
    previous = current[np.maximum(np.arange(len(rows)) - 1, 0)]
    previous[::4] = current[::4]  # Reset observations include an identical previous block.
    observations = np.concatenate((current, previous, rows[:, 3:]), axis=1)
    if trajectory is not None:
        with np.load(trajectory, allow_pickle=False) as archive:
            provenance = json.loads(archive["provenance"].item())
            if (provenance.get("source_policy_contract") or provenance["contract"]) != contract:
                raise ValueError("trajectory observations belong to a different training contract")
            samples = archive["observations"]
            if samples.shape[-1:] != (39,) or samples.dtype != np.float32 or not np.isfinite(samples).all():
                raise ValueError("expected finite float32 Reach trajectory observations")
            samples = samples.reshape(-1, 39)
            if len(samples) == 0:
                raise ValueError("Reach trajectory contains no observations")
            indices = np.linspace(0, len(samples) - 1, min(256, len(samples)), dtype=int)
            observations = np.concatenate((observations, samples[indices]), axis=0)
    return observations, len(rows)


def maniskill_export(checkpoint: Path, trajectory: Path | None, torch):
    from maniskill_parallel_rl.sac_baseline import Actor

    payload = torch.load(checkpoint, map_location="cpu", weights_only=True)
    contract, config = payload["contract"], payload["config"]
    environment = reach_environment(contract)
    if config["contract"] != contract or config["hidden_sizes"] != [256, 256] or config["activation"] != "ReLU":
        raise ValueError("unexpected Reach actor architecture or source configuration")
    spaces = SimpleNamespace(single_observation_space=SimpleNamespace(shape=(39,)),
                             single_action_space=SimpleNamespace(shape=(4,), high=np.ones(4, np.float32),
                                                                 low=-np.ones(4, np.float32)))
    if environment["task"] == LAB_REACH_TASK:
        spaces.action_mask = torch.tensor(contract["action_mask"], dtype=torch.float32)
        spaces.fixed_action = torch.tensor(contract["fixed_action"], dtype=torch.float32)
        spaces.active_action_dim = 3
    actor = Actor(spaces, config["hidden_sizes"]).eval()
    state = payload["actor"]
    for key, tensor in actor.state_dict().items():
        value = state[key]
        if value.shape != tensor.shape or value.dtype != torch.float32 or not torch.isfinite(value).all():
            raise ValueError(f"invalid Reach actor tensor: {key}")
        if key in ("action_scale", "action_bias") and not torch.equal(value, tensor):
            raise ValueError(f"unsupported Reach actor output rescaling: {key}")
    actor.load_state_dict(state, strict=True)
    observations, bank_samples = reach_parity_observations(torch, contract, trajectory)
    with torch.inference_mode():
        reference = actor.get_eval_action(torch.from_numpy(observations)).numpy()
    weights = {f"{part}{i}": state[f"{name}.{part}"].numpy()
               for i, name in enumerate(("backbone.0", "backbone.2", "fc_mean")) for part in ("weight", "bias")}
    digest = sha256_file(checkpoint)
    transitions = payload["collected"]
    manifest = {"environment": environment, "controller": REACH_CONTROLLER, "policy_hz": contract["control_freq"],
                "source_contract": contract, "source_checkpoint": checkpoint.name, "transitions": transitions,
                "training": config, "source_actor_sha256": digest}
    report_path = checkpoint.with_name(f"development-{transitions}.json")
    if report_path.is_file():
        report = json.loads(report_path.read_text(encoding="utf-8"))
        if (report["provenance"]["checkpoint_sha256"] != digest or report["transitions"] != transitions
                or report["provenance"]["source_policy_contract"] != contract):
            raise ValueError("Reach development report disagrees with checkpoint")
        manifest["evaluation"] = {key: report[key] for key in (
            "split", "episodes", "episode_success", "final_success", "mean_return", "return_std", "mean_final_tcp_error_m",
        )}
        manifest["evaluation_sha256"] = sha256_file(report_path)
    parity = {"reach_bank_samples": bank_samples, "trajectory_samples": len(observations) - bank_samples}
    if trajectory is not None:
        parity["trajectory_sha256"] = sha256_file(trajectory)
    return manifest, weights, observations, reference, parity


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True, help="original MJX directory or ManiSkill Reach actor .pt")
    parser.add_argument("--output", type=Path, required=True, help="new directory for deployable artifact")
    parser.add_argument("--reach-trajectory", type=Path, help="optional native Reach evaluation NPZ for extra parity cases")
    args = parser.parse_args()
    output = args.output.absolute()
    if output.exists() or output.is_symlink():
        parser.error("--output must be a new directory")
    if args.reach_trajectory is not None and args.checkpoint.suffix != ".pt":
        parser.error("--reach-trajectory requires a ManiSkill .pt checkpoint")

    import torch

    if args.checkpoint.suffix == ".pt":
        manifest, weights, observations, reference, parity = maniskill_export(args.checkpoint, args.reach_trajectory, torch)
    else:
        manifest, weights, observations, reference, parity = mjx_export(args.checkpoint)
    if not np.isfinite(reference).all() or np.any(np.abs(reference) > 1):
        raise ValueError("native policy returned invalid actions for parity")

    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as temp:
        staging = Path(temp) / "artifact"
        staging.mkdir()
        model = staging / "model.npz"
        np.savez(model, **weights)
        layers = load_mean_layers(model, torch)
        deployed = np.stack([evaluate_mean(torch, layers, obs, manifest["environment"]["task"]) for obs in observations])
        error = np.abs(reference - deployed)
        parity.update(samples=len(observations), task_id=None, tolerance=PARITY_TOLERANCE,
                      max_abs_error=float(error.max()), mean_abs_error=float(error.mean()), torch=torch.__version__)
        if parity["max_abs_error"] > PARITY_TOLERANCE:
            raise ValueError(f"native/deployment policy parity failed: {parity}")
        np.savez(staging / "parity.npz", observations=observations, native_actions=reference)
        manifest.update(format=FORMAT, inference="tanh_mean", model_sha256=sha256_file(model),
                        parity_sha256=sha256_file(staging / "parity.npz"), parity=parity)
        (staging / "manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        CubePolicy(staging)
        staging.rename(output)
    print(json.dumps(parity, indent=2))


if __name__ == "__main__":
    main()
