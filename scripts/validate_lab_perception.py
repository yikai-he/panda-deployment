#!/usr/bin/env python3
"""Check the lab GPU stack, then qualify perception on a recorded RGB-D episode."""

from __future__ import annotations

import argparse
import csv
import json
import subprocess
import sys
import tempfile
import traceback
from contextlib import redirect_stderr, redirect_stdout
from itertools import islice
from pathlib import Path

import cv2
import numpy as np
import yaml

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from panda_deployment.perception.foundationpose import foundationpose_model_files
from panda_deployment.perception.runtime import build_segmenter
from panda_deployment.perception.segmenter import MaskValidationConfig, validate_mask
from panda_deployment.perception.sources import RecordedSequenceSource

YOLO_SMOKE_FRAMES = 12


def prepare_episode(source: RecordedSequenceSource, output: Path, *, preflight_only: bool) -> Path:
    """Use a derived pinhole episode when the recorder saved distorted color."""
    camera = json.loads((source.root / "camera.json").read_text())
    if "depth_scale" not in camera:
        raise ValueError("record the verified depth_scale in camera.json before lab validation")
    metadata_path = source.root / "metadata.json"
    metadata = json.loads(metadata_path.read_text()) if metadata_path.is_file() else {}
    coefficients = np.asarray(camera.get("D", []), dtype=float)
    rectified = camera.get("rectified", metadata.get("rectified")) is True
    needs_rectification = bool(np.any(coefficients)) and not rectified
    timestamps_path = source.root / "timestamps.csv"
    add_timestamps = timestamps_path.is_file() and not source.rgb_paths.keys() <= source.timestamps.keys()
    if not needs_rectification and not add_timestamps:
        return source.root

    if add_timestamps:
        with timestamps_path.open(newline="", encoding="utf-8") as stream:
            entries = [(row["frame"], int(row["rgb_timestamp_ns"]))
                       for row in csv.DictReader(stream)]
        stamps = dict(entries)
        if len(entries) != len(stamps) or stamps.keys() != source.rgb_paths.keys():
            raise ValueError("timestamps.csv must have one RGB timestamp per exact frame ID")
        camera["timestamps_ns"] = stamps

    output.mkdir()
    if needs_rectification:
        if (camera.get("distortion_model") != "plumb_bob"
                or coefficients.shape != (5,) or not np.isfinite(coefficients).all()):
            raise ValueError("lab replay supports unrectified plumb_bob with five finite coefficients")
        first = next(iter(source))
        size = first.rgb.shape[1], first.rgb.shape[0]
        if (camera.get("width", size[0]), camera.get("height", size[1])) != size:
            raise ValueError("camera.json dimensions differ from the recording")
        maps = cv2.initUndistortRectifyMap(source.K, coefficients, None, source.K, size, cv2.CV_32FC1)
        masks = source.root / "masks"
        for folder in ("rgb", "depth", "masks"):
            (output / folder).mkdir()
        selected_ids = source.ids[:YOLO_SMOKE_FRAMES] if preflight_only else source.ids
        for frame_id in selected_ids:
            color = cv2.imread(str(source.rgb_paths[frame_id]), cv2.IMREAD_COLOR)
            depth = cv2.imread(str(source.depth_paths[frame_id]), cv2.IMREAD_UNCHANGED)
            if (color is None or depth is None or color.shape[:2] != size[::-1]
                    or depth.shape != size[::-1] or depth.dtype.kind not in "ui"):
                raise ValueError(f"invalid aligned RGB-D PNG pair: {frame_id}")
            files = [("rgb", color, cv2.INTER_LINEAR), ("depth", depth, cv2.INTER_NEAREST)]
            mask_path = masks / f"{frame_id}.png"
            if mask_path.is_file():
                mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
                if mask is None or mask.shape != depth.shape:
                    raise ValueError(f"mask dimensions differ from the color grid: {mask_path}")
                files.append(("masks", mask, cv2.INTER_NEAREST))
            for folder, image, mode in files:
                corrected = cv2.remap(image, *maps, mode)
                path = output / folder / f"{frame_id}.png"
                if not cv2.imwrite(str(path), corrected):
                    raise OSError(f"could not write {path}")
        camera.update(D=[0.0] * 5, rectified=True)
    else:
        for folder in ("rgb", "depth", "masks"):
            original = source.root / folder
            if original.is_dir():
                (output / folder).symlink_to(original.resolve(), target_is_directory=True)
    (output / "camera.json").write_text(json.dumps(camera, indent=2), encoding="utf-8")
    print(f"Prepared {output} from {source.root}, undistorted={needs_rectification}", flush=True)
    return output


def check_gpu(repository: Path) -> None:
    import torch

    print(f"Python {sys.version.split()[0]}, NumPy {np.__version__}, OpenCV {cv2.__version__}")
    print(f"PyTorch {torch.__version__}, build CUDA {torch.version.cuda}", flush=True)
    if not torch.cuda.is_available():
        raise RuntimeError("PyTorch CUDA is unavailable in this environment")
    torch.cuda.set_device(0)
    device = torch.device("cuda:0")
    print(f"GPU: {torch.cuda.get_device_name(device)}, SM {torch.cuda.get_device_capability(device)}")
    sample = torch.ones((16, 16), device=device)
    if (sample @ sample)[0, 0].item() != 16:
        raise RuntimeError("unexpected PyTorch CUDA matmul result")

    print("Testing PyTorch3D CUDA knn_points", flush=True)
    import pytorch3d
    from pytorch3d.ops import knn_points

    points = torch.zeros((1, 2, 3), device=device)
    if knn_points(points, points, K=1).dists.sum().item() != 0:
        raise RuntimeError("unexpected PyTorch3D KNN result")
    print(f"PyTorch3D {pytorch3d.__version__}: {pytorch3d.__file__}")

    print("Testing NVDiffRast CUDA rasterization", flush=True)
    import nvdiffrast.torch as dr

    vertices = points.new_tensor([[[-0.8, -0.8, 0, 1], [0.8, -0.8, 0, 1], [0, 0.8, 0, 1]]])
    triangles = torch.tensor([[0, 1, 2]], dtype=torch.int32, device=device)
    raster, _ = dr.rasterize(dr.RasterizeCudaContext(), vertices, triangles, resolution=[16, 16])
    if not (raster[..., 3] > 0).any().item():
        raise RuntimeError("NVDiffRast emitted no triangle pixels")
    print(f"NVDiffRast: {dr.__file__}")

    print("Checking FoundationPose mycpp and testing its Warp CUDA depth filter", flush=True)
    sys.path.insert(0, str(repository))
    import estimater
    import Utils

    if Path(estimater.__file__).resolve() != repository / "estimater.py":
        raise RuntimeError(f"wrong FoundationPose checkout: {estimater.__file__}")
    extension = getattr(Utils, "mycpp", None)
    extension_file = getattr(extension, "__file__", "") or ""
    if Path(extension_file).suffix != ".so" or not callable(getattr(extension, "cluster_poses", None)):
        raise RuntimeError("FoundationPose mycpp is missing or incompatible; check the Python ABI and build path")
    print(f"mycpp: {extension_file}", flush=True)
    warp = getattr(Utils, "wp", None)
    if warp is None or not warp.is_cuda_available():
        raise RuntimeError("Warp CUDA is unavailable; driver 545 requires a CUDA 12 build, such as 1.18.0+cu12")
    print(f"Warp {warp.__version__}: {warp.__file__}", flush=True)
    filtered = Utils.erode_depth(sample)
    if not filtered.is_cuda or not torch.allclose(filtered, sample):
        raise RuntimeError("unexpected result from the FoundationPose Warp CUDA kernel")
    torch.cuda.synchronize()


def validate(args: argparse.Namespace, output: Path, log) -> None:
    config_path = args.config.resolve()
    config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    episode = (args.input or Path(config["lab"]["episode"])).expanduser().resolve()
    models = config["models"]
    repository = Path(models["foundationpose_repository"]).expanduser().resolve()
    weights = Path(models["foundationpose_weights"]).expanduser().resolve()
    mesh_path = Path(models["mesh"]).expanduser().resolve()
    print(f"Config: {config_path}\nEpisode: {episode}\nFoundationPose: {repository}", flush=True)
    for path in (repository / "estimater.py", mesh_path, Path(models["yolo_weights"]).expanduser()):
        if not path.is_file() or path.stat().st_size == 0:
            raise ValueError(f"required asset missing or empty: {path}")
    for path in foundationpose_model_files(repository, weights):
        if path.stat().st_size == 0:
            raise ValueError(f"empty FoundationPose predictor file: {path}")
        print(f"FoundationPose asset: {path}")
    check_gpu(repository)

    import trimesh

    mesh = trimesh.load(str(mesh_path), force="mesh")
    print(f"CAD: {mesh_path}\nCAD extents (m): {mesh.extents}", flush=True)
    if mesh.is_empty or not np.allclose(mesh.extents, config["red_cube"]["target_size_m"], atol=0.001):
        raise ValueError("CAD bounds do not match the configured cube size in metres")

    source = RecordedSequenceSource(episode, **config["source"])
    replay_input = prepare_episode(source, output / "prepared_episode", preflight_only=args.preflight_only)
    print(f"Loading the YOLO weights and segmenting up to {YOLO_SMOKE_FRAMES} recorded RGB-D frames", flush=True)
    segmenter = build_segmenter(config)
    mask_config = MaskValidationConfig(**config["validation"]["mask"])
    for frame in islice(RecordedSequenceSource(replay_input, **config["source"]), YOLO_SMOKE_FRAMES):
        detection = segmenter.detect(frame)
        if detection is not None and validate_mask(frame, detection.mask, mask_config)[0]:
            print(f"YOLO selected frame {frame.frame_number}, mask pixels={detection.mask.sum()}, "
                  f"confidence={detection.confidence:.3f}", flush=True)
            if not cv2.imwrite(str(output / "yolo_mask.png"), detection.mask.astype(np.uint8) * 255):
                raise OSError("could not save the selected YOLO mask")
            break
    else:
        raise RuntimeError(f"YOLO produced no valid mask in the first {YOLO_SMOKE_FRAMES} recorded frames")
    if args.preflight_only:
        return

    # Release the smoke model and cached allocations before the replay child
    # constructs its own models. Both processes can otherwise occupy the GPU.
    del segmenter
    import torch

    torch.cuda.empty_cache()
    replay_output = output / "replay"
    command = [sys.executable, "-u", str(PROJECT / "scripts/replay_perception.py"),
               "--input", str(replay_input), "--config", str(config_path),
               "--output", str(replay_output), "--save-reproducibility-manifest"]
    if args.save_visualization:
        command.append("--save-visualization")
    if args.policy_config:
        command.extend(("--policy-config", str(args.policy_config.resolve())))
    if args.state_estimation_config:
        command.extend(("--state-estimation-config", str(args.state_estimation_config.resolve())))
    print("Running the complete replay in a fresh process", flush=True)
    subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True)
    metrics = json.loads((replay_output / "metrics.json").read_text())
    print(json.dumps(metrics, indent=2), flush=True)
    if (metrics["frames"] != len(source.ids) or metrics["first_successful_registration"] is None
            or metrics["events"].get("tracked", 0) == 0):
        raise RuntimeError("replay qualification needs all source frames and accepted registration/tracking")
    if args.policy_config and not metrics["policy"]["valid_actions"]:
        raise RuntimeError("policy replay produced no valid actions")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--input", type=Path, help="override the configured lab.episode directory")
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--preflight-only", action="store_true", help="check GPU, assets and real YOLO without full replay")
    parser.add_argument("--policy-config", type=Path, help="enable diagnostic policy inference during replay")
    parser.add_argument("--state-estimation-config", type=Path, help="optional position-estimation diagnostics during replay")
    parser.add_argument("--save-visualization", action="store_true", help="save replay status video")
    args = parser.parse_args(argv)
    if args.preflight_only and args.policy_config:
        parser.error("--policy-config requires a full replay")
    args.output_root.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix="lab-perception-", dir=args.output_root.resolve()))
    log_path = output / "run.log"
    print(f"Lab validation output: {output}\nLog: {log_path}", flush=True)
    error = None
    with log_path.open("w", encoding="utf-8", buffering=1) as log, redirect_stdout(log), redirect_stderr(log):
        try:
            validate(args, output, log)
        except Exception as exc:
            traceback.print_exc()
            error = exc
    if error is not None:
        print(f"Lab validation failed: {error}", file=sys.stderr)
        return 1
    print("Lab perception validation passed.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
