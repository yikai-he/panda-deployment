"""Read-only Lab-v3 perception, with optional decision-aligned 39D diagnostics."""
import argparse
import os
from contextlib import nullcontext
import json
from pathlib import Path
import sys
import time

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from panda_deployment.experiment_log import print_summary, metadata, update_csv, write_json
from panda_deployment.lab_async import pose_record, run_live
from panda_deployment.lab_episode import Decisions
from panda_deployment.lab_policy import LabPolicy
from panda_deployment.lab_tasks import ROOT, TASKS, task_path
from panda_deployment.lab_site import validate_camera
from panda_deployment.perception.lab_pipeline import LabPipeline, foundationpose_runtime, nail_axis, resources
from panda_deployment.perception.sources import LiveFrameSource, RecordedSequenceSource


def check(task, config, *, fixed_axis=False):
    cfg, targets = resources(task, config)
    missing = []
    for key, (mesh, checkpoint, label) in targets.items():
        print(task, key, mesh.name, label, checkpoint)
        if not checkpoint.is_file():
            missing.append(str(checkpoint))
    try:
        repo, weights, build = foundationpose_runtime(cfg)
        print("FoundationPose", repo, "weights", weights, "C++", build)
    except (OSError, ValueError) as exc:
        missing.append(str(exc))
    if "nail_disk" in targets and fixed_axis:
        try:
            print("Nail axis", nail_axis(cfg).camera)
        except (OSError, ValueError, yaml.YAMLError) as exc:
            missing.append(str(exc))
    if missing:
        print("Missing assets:", *missing, sep="\n", file=sys.stderr)
    return not missing


def run(frames, pipeline, decisions, log, limit):
    summary = dict(frames=0, observations=0, previews=0, observation_errors=0,
                   task_success=None, status="stream_end", execution_disabled=True)
    for count, frame in enumerate(frames, 1):
        start = time.monotonic_ns()
        poses = pipeline.process_frame(frame)
        record = pose_record(frame, poses)
        record["stage_ms"] = getattr(pipeline, "stage_ms", {})
        if decisions:
            record.update(decisions.sample(frame, poses))
        end = time.monotonic_ns()
        record["processing_ms"] = (end - start) / 1e6
        if frame.acquisition_monotonic_ns is not None:
            record["age_ms"] = (end - frame.acquisition_monotonic_ns) / 1e6
        print(json.dumps(record, allow_nan=False), file=log, flush=True)
        summary["frames"] = count
        summary["observations"] += int("observation" in record)
        summary["previews"] += int("preview" in record)
        summary["observation_errors"] += int("observation_error" in record)
        if decisions and decisions.episode.terminal:
            summary.update(status=decisions.episode.terminal, task_success=record["episode"]["task_success"])
            summary.update(decisions.episode.metrics.report())
            return summary
        if limit and count >= limit:
            summary["status"] = "frame_limit"
            break
    if decisions and decisions.states and not limit:
        raise ValueError(f"Unmatched decision frames: {sorted(decisions.states)[:10]}")
    if decisions:
        summary.update(decisions.episode.metrics.report())
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=TASKS, required=True)
    parser.add_argument("--config", type=Path, default=ROOT / "configs/lab_perception.yaml")
    parser.add_argument("--calibration", type=Path, default=ROOT / "configs/local/calibration.yaml")
    parser.add_argument("--episode", type=Path, help="Optional decision settings YAML")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--limit", type=int)
    parser.add_argument("--visualize", action="store_true", help="Show the live episode overlay")
    parser.add_argument("--setup-only", action="store_true", help="Capture setup without a policy or execution")
    parser.add_argument("--task-stream", action="store_true", help="Write live decisions for separately authorized ROS execution")
    parser.add_argument("--sync-live", action="store_true", help="Use original synchronous live baseline")
    policy = parser.add_mutually_exclusive_group()
    policy.add_argument("--mock-policy", action="store_true", help="Read-only deterministic action preview")
    policy.add_argument("--checkpoint", type=Path, help="Read-only Lab-v3 SAC Expert or multi-head BC .pt preview")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true")
    mode.add_argument("--replay", type=Path)
    mode.add_argument("--live", type=Path, help="RealSense YAML with live.camera settings")
    args = parser.parse_args()
    if args.task == "hammer" and (args.setup_only or args.task_stream or args.check):
        if args.episode is None or args.episode.resolve() == task_path(args.task):
            args.episode = task_path(args.task)
    if args.check:
        if args.mock_policy or args.checkpoint or args.task_stream or args.sync_live or args.setup_only or args.visualize:
            parser.error("--check cannot run a policy or stream")
        return 0 if check(args.task, args.config, fixed_axis=args.episode != task_path(args.task)) else 1
    del args.check
    try:
        return run_perception(**vars(args))
    except (ValueError, KeyError, TypeError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))


def run_perception(task, *, episode, output, live=None, checkpoint=None, task_stream=False,
                   config=ROOT / "configs/lab_perception.yaml",
                   calibration=ROOT / "configs/local/calibration.yaml",
                   replay=None, mock_policy=False, sync_live=False, limit=None,
                   experiment=None, stage=None, seed=None, setup_only=False, visualize=False):
    if visualize and (not live or not episode or sync_live):
        raise ValueError("--visualize requires asynchronous --live and --episode")
    if setup_only and (not live or not episode or task_stream or checkpoint or mock_policy or sync_live or limit is not None):
        raise ValueError("--setup-only requires --live and --episode without policy, streaming or frame limit")
    if bool(live) == bool(replay):
        raise ValueError("Select exactly one live or replay source")
    if task_stream and not (live and episode and checkpoint
                            and not sync_live and not mock_policy and limit is None):
        raise ValueError("--task-stream requires an async Lab-v3 task, live episode and real checkpoint")
    if sync_live and not (live and episode):
        raise ValueError("--sync-live requires --live and --episode")
    preview = None
    if mock_policy or checkpoint:
        if not episode:
            raise ValueError("Policy previews require --episode with --live or --replay")
        preview = LabPolicy(task, mock=mock_policy, checkpoint=checkpoint)
    if not output or (limit is not None and limit < 1):
        raise ValueError("Provide a new --output directory and a positive limit if specified")
    decisions = None
    auto_disk = task == "hammer" and (task_stream or setup_only) and episode == task_path(task)
    if episode:
        axis = nail_axis(yaml.safe_load(config.read_text())) if task == "hammer" and not auto_disk else None
        decisions = Decisions(task, episode, calibration, replay,
                              preview=preview, nail=axis, task_stream=task_stream or setup_only)
    if replay:
        source = nullcontext(RecordedSequenceSource(replay))
    else:
        from panda_deployment.perception.realsense import create_camera
        live_config = yaml.safe_load(live.read_text())["live"]
        camera = live_config["camera"]
        if (task_stream or (setup_only and task in ("window_open", "window_close"))) and camera.get("startup_hardware_reset") is True:
            camera = dict(camera, reset_before_stream=camera.get("reset_before_stream", True))
        backend = validate_camera(camera) if task_stream or setup_only else create_camera(camera)
        if decisions and camera.get("frame_id") != decisions.builder.camera:
            raise ValueError("Live camera and calibrated optical frame differ")
        source = LiveFrameSource(
            backend, no_frame_timeout_s=float(live_config.get("source", {}).get("no_frame_timeout_s", 10.0))
        )
    output.mkdir(parents=True, exist_ok=False)
    output = output.resolve()
    config = config.resolve()
    print("Output", output, flush=True)

    def build():
        if auto_disk:
            return LabPipeline.build(task, config, output, axis=decisions.nail)
        return LabPipeline.build(task, config, output)

    source_name = preview.source if preview else "observation_only"
    if task_stream:
        cfg = yaml.safe_load(config.read_text())
        files = dict(camera=live, episode=episode, calibration=calibration, perception=config,
                     task=ROOT / "configs/tasks" / f"{task}.yaml")
        for key in ("registry", "foundationpose_config", "nail_axis_config"):
            if cfg.get(key) and (key != "nail_axis_config" or (task == "hammer" and not auto_disk)):
                files[key] = ROOT / cfg[key]
        info = metadata(task, source_name, checkpoint, files, experiment=experiment, stage=stage, seed=seed)
        write_json(output / "experiment.json", info)

    try:
        if live and decisions and not sync_live:
            with source as frames:
                summary = run_live(frames, build, decisions, output, limit, task_stream=task_stream,
                                   setup_only=setup_only, visualize=visualize)
        else:
            pipeline = build()
            with source as frames, (output / "frames.jsonl").open("x") as log:
                summary = run(frames, pipeline, decisions, log, limit)
    except (Exception, KeyboardInterrupt) as exc:
        if task_stream:
            summary = decisions.episode.metrics.report()
            if getattr(decisions, "recovery", None):
                summary.update(decisions.recovery.report(time.monotonic_ns()))
            summary.update(status="interrupted" if isinstance(exc, KeyboardInterrupt) else "error",
                           evaluation_complete=False, task_success=None, error_type=type(exc).__name__,
                           error=str(exc), task=task, source=source_name, run_id=info["run_id"])
            try:
                write_json(output / "episode.json", summary)
                update_csv(output, info, summary)
            except OSError as write_error:
                print(f"Cannot save interrupted episode: {write_error}", file=sys.stderr)
            if not os.getenv("PANDA_PARENT_SUMMARY"):
                print_summary(output)
        raise
    if decisions:
        summary.update(task=task, source=source_name)
        if task_stream:
            summary["run_id"] = info["run_id"]
        write_json(output / "episode.json", summary)
        if task_stream:
            update_csv(output, info, summary)
            if not os.getenv("PANDA_PARENT_SUMMARY"):
                print_summary(output)
    return 0


if __name__ == "__main__":
    sys.exit(main())
