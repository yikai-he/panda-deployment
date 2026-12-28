"""Offline cross-project checks. No camera, models, ROS, or environment simulator."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation
import torch
import trimesh

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from panda_deployment.lab_episode import Episode, MockExecutor
from panda_deployment.lab_policy import LabPolicy
from panda_deployment.lab_tasks import DYNAMIC_TASKS, TASKS, CONTROL, load_task, training_goal
from panda_deployment.perception.interfaces import ObjectPoseEstimate, RGBDFrame, TrackingStatus
from panda_deployment.perception.lab_pipeline import resources
from panda_deployment.perception.task_observation import TaskObservationBuilder


def verify(training, mock_policy=False, episode_output=None):
    sys.path.insert(0, str(training / "src"))
    from maniskill_parallel_rl.lab_v3 import task_config
    from maniskill_parallel_rl.observations import current_frame
    from maniskill_parallel_rl.real_layout import world, rotation, Layout

    raw = (training / "configs/tasks.json").read_bytes()
    cfg = json.loads(raw)
    manifest = json.loads((ROOT / "configs/lab_cad/manifest.json").read_text())
    if manifest["tasks_sha256"] != hashlib.sha256(raw).hexdigest() or CONTROL != cfg["control"]:
        raise ValueError("Check training configuration and regenerate geometry")
    extrinsic = np.eye(4)
    extrinsic[:3, :3] = Rotation.from_euler("xy", [2.8, 0.1]).as_matrix()
    extrinsic[:3, 3] = [0.4, 0.05, 0.95]
    site = dict(status="calibrated", reference="synthetic", camera_frame="fixture",
                T_base_camera=extrinsic)
    if episode_output:
        if not mock_policy:
            raise ValueError("--episode-output requires --mock-policy")
        episode_output.mkdir(parents=True, exist_ok=False)
    meshes = set()
    for task in TASKS:
        settings = load_task(task)
        # Training defaults can change independently of the bundled experts.
        checkpoint = Path(settings["artifact"])
        if checkpoint.is_file():
            from panda_deployment.lab_tasks import check_training
            contract = torch.load(checkpoint, map_location="cpu", weights_only=True)["contract"]
            check_training(settings, contract)
            cfg = contract["layout"]
        elif task == "window_open":
            # Offline-only legacy window layout in this checkout.
            cfg = json.loads(raw)
        else:
            cfg = task_config(task)
        if (settings["training_goal"] != training_goal(task, cfg)
                or settings["gripper_mode"] != cfg["gripper_mode"][task]):
            raise ValueError(task)
        _, targets = resources(task, ROOT / "configs/lab_perception.yaml")
        for key, (path, _, _) in targets.items():
            if key not in meshes:
                mesh = trimesh.load(str(path), force="mesh")
                if not mesh.is_volume or not np.isfinite(mesh.vertex_normals).all():
                    raise ValueError(key)
                print(key, "extents (mm)", np.round(mesh.extents * 1000, 3))
                meshes.add(key)
        layout = Layout(task, cfg)
        goal = world(layout.goal)
        builder = TaskObservationBuilder(task, site, goal)
        preview = LabPolicy(task, mock=True) if mock_policy else None
        if preview:
            settings = dict(goal_world_m="auto", table_z_base_m=layout.z)
            if task.startswith("window_"):
                settings.update(closed_marker_base_m=layout.point(0), opening_axis_base=layout.R @ layout.axis)
            nail = None
            if task == "hammer":
                zero = np.eye(4)
                zero[:3, :3], zero[:3, 3] = layout.R, layout.point(0)
                nail = SimpleNamespace(zero=np.linalg.inv(extrinsic) @ zero)
            episode = Episode(task, settings, builder.world_camera, nail)
            executor = MockExecutor(task, [.45, -.02, .13], .06 if task in DYNAMIC_TASKS else 0.)
        previous = None
        rows = []
        samples = CONTROL["horizon"] + 1 if episode_output else 5
        for n in range(samples):
            # Scripted object poses are independent of the mock arm.
            # Leave three samples at the endpoint for geometric confirmation.
            phase = 4 * min(n / (samples - 3 if episode_output else samples - 1), 1.)
            frame = RGBDFrame(np.zeros((2, 2, 3), np.uint8), np.ones((2, 2), np.float32),
                              np.eye(3), n, n * 125000000, "fixture")
            tcp = np.array([0.45 + n * 0.003, -0.02, 0.13])
            width = 0.06 - n * 0.005 if task in DYNAMIC_TASKS else 0.
            if preview:
                tcp, width = executor.tcp, executor.width
                np.testing.assert_equal(executor.time_ns, frame.timestamp_ns)
            pads = torch.tensor(np.stack([world(tcp) + [0, dy, 0]
                                          for dy in (-width/2, width/2)]))[None]
            poses, objects = {}, []
            for key in targets:
                base = np.eye(4)
                base[:3, :3] = rotation(layout.yaw + (0 if key == "nail_disk" else phase * 0.03))
                if key in ("cube", "cuboid", "hammer_body"):
                    if episode_output and task.startswith("push_"):
                        base[:3, 3] = layout.body + (layout.goal - layout.body) * (phase / 4)
                    else:
                        base[:3, 3] = layout.body + [0.001*phase, 0, 0]
                else:
                    base[:3, 3] = layout.point(layout.start + (layout.end-layout.start)*phase/4)
                camera = np.linalg.inv(extrinsic) @ base
                poses[key] = ObjectPoseEstimate(key, frame.timestamp_ns, "fixture", camera, True,
                                                TrackingStatus.TRACKED, n)
                quat = Rotation.from_matrix(rotation(np.pi/2) @ base[:3, :3]).as_quat()
                q = None if task.startswith("window_") else torch.tensor(np.roll(quat, 1))[None]
                objects.append((torch.tensor(world(base[:3, 3]))[None], q))
            current = current_frame(pads, *objects[0], objects[1] if task == "hammer" else None)[0].numpy()
            expected = np.concatenate([current, current if previous is None else previous, goal])
            actual = builder.observe(frame, poses, tcp, width)
            np.testing.assert_allclose(actual, expected, atol=1e-6, rtol=0, err_msg=task)
            if preview:
                result = episode.advance(actual, preview)
                np.testing.assert_allclose(actual[36:], goal, atol=1e-6, rtol=0, err_msg=task)
                if episode_output:
                    rows.append(json.dumps(dict(synthetic=True, task=task, tick=n,
                                                time_ns=executor.time_ns, **result), allow_nan=False))
                if episode.terminal:
                    np.testing.assert_equal(result["episode"]["status"], "horizon")
                    np.testing.assert_equal("preview" in result, False)
                    break
                row = result["preview"]
                executor.step(row)
                delta = np.clip(goal - world(tcp), -.02, .02)
                np.testing.assert_allclose(row["requested_delta_base_m"],
                                           [delta[1], -delta[0], delta[2]], atol=1e-6)
                np.testing.assert_allclose(row["masked_action"][3],
                                           2 * width / .085 - 1 if task in DYNAMIC_TASKS else 1, atol=1e-6)
            previous = current
        if episode_output:
            np.testing.assert_equal(episode.terminal, "horizon")
            np.testing.assert_equal(executor.tick, CONTROL["horizon"])
            np.testing.assert_equal(episode.metrics.final, True)
            (episode_output / f"{task}.jsonl").write_text("\n".join(rows) + "\n")
        print(task, f"{n+1}/{n+1} observations match", "+ auto goal / mock feedback" if preview else "")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--training", type=Path, default=ROOT.parent / "maniskill-parallel-rl")
    parser.add_argument("--mock-policy", action="store_true")
    parser.add_argument("--episode-output", type=Path, help="Record complete fixed-horizon synthetic episodes")
    args = parser.parse_args()
    verify(args.training, args.mock_policy, args.episode_output)
