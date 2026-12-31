"""Per-run provenance, ROS receipts and a small shared CSV. No ROS or ML imports."""
import csv
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
from queue import SimpleQueue
import subprocess
import sys
import tempfile
from threading import Thread
import time
import uuid

from .lab_tasks import ROOT

FIELDS = (
    "run_id", "directory", "started_utc", "experiment", "stage", "seed", "task", "source",
    "checkpoint", "checkpoint_sha256", "git_commit", "git_dirty", "status", "executed_steps",
    "evaluation_complete", "episode_success", "final_success", "first_success_step",
    "success_steps", "observed_steps", "success_ratio", "effective_hz", "missed_ticks",
    "observation_errors", "dropped_camera_frames", "policy_p50_ms", "policy_p95_ms",
    "sent", "accepted", "rejected",
    "execution_outcome", "motion_status", "stop_reason",
)


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def metadata(task, source, checkpoint, files, *, experiment=None, stage=None, seed=None):
    paths = {key: Path(path) for key, path in files.items() if path and Path(path).is_file()}
    hashes = {path: digest(path) for path in set(paths.values())}
    info = dict(run_id=uuid.uuid4().hex, started_utc=datetime.now(timezone.utc).isoformat(),
                task=task, source=source, experiment=experiment, stage=stage, seed=seed,
                config_sha256={k: hashes[path] for k, path in paths.items()})
    if checkpoint:
        path = Path(checkpoint)
        if path.is_dir():
            path = path / "model.npz"
        info.update(checkpoint=path.name, checkpoint_sha256=digest(path))
    if (ROOT / ".git").exists():
        def git(*args):
            return subprocess.check_output(["git", *args], cwd=ROOT, timeout=2,
                                           stderr=subprocess.DEVNULL, text=True).strip()
        try:
            info.update(git_commit=git("rev-parse", "HEAD"), git_dirty=bool(git("status", "--porcelain")))
        except (OSError, subprocess.SubprocessError):
            pass
    elif (ROOT / "LAB_COMMIT").is_file():
        # An exported snapshot identifies its source, not local modifications.
        revision = (ROOT / "LAB_COMMIT").read_text().strip()
        if len(revision) in (40, 64) and all(c in "0123456789abcdef" for c in revision):
            info["git_commit"] = revision
    return info


def write_json(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    tmp.replace(path)


def update_csv(output, info, values):
    """Merge independent policy and sender completions, in either order."""
    path = output.parent / "summary.csv"
    try:
        # Serialize only the short end-of-run update on the local Linux filesystem.
        fd = os.open(output.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX)
            rows = {}
            if path.exists():
                with path.open(newline="", encoding="utf-8") as stream:
                    reader = csv.DictReader(stream)
                    if reader.fieldnames != list(FIELDS):
                        raise ValueError("unrelated summary.csv, refusing to overwrite")
                    for row in reader:
                        rows[row["run_id"]] = row
            row = rows.setdefault(info["run_id"], {})
            row.update(info, directory=output.name)
            row.update(values)
            policy = values.get("timing_ms", {}).get("policy")
            if policy:
                row.update(policy_p50_ms=policy["p50"], policy_p95_ms=policy["p95"])
            with tempfile.NamedTemporaryFile(mode="w", dir=output.parent, delete=False,
                                             newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, FIELDS, extrasaction="ignore")
                writer.writeheader()
                writer.writerows(rows.values())
            os.replace(stream.name, path)
        finally:
            os.close(fd)
    except (OSError, ValueError, csv.Error, KeyError) as exc:
        print(f"Cannot update {path}: {exc}", file=sys.stderr)


def log_execution(frames, send):
    """Only queue events on the sender loop. Drain after ROS cleanup."""
    output = frames.resolve(strict=True).parent
    events = SimpleQueue()
    counts = dict(sent=0, accepted=0, rejected=0)

    def record(event, data):
        events.put(dict(event=event, monotonic_ns=time.monotonic_ns(), data=data))

    def write():
        try:
            for item in iter(events.get, None):
                stream.write(json.dumps(item, allow_nan=False) + "\n")
                stream.flush()
                if item["event"] == "sent":
                    counts["sent"] += 1
                elif item["event"] == "receipt":
                    counts["accepted" if item["data"]["accepted"] else "rejected"] += 1
        except (OSError, ValueError, TypeError) as exc:
            counts["execution_outcome"] = "log_error"
            print(f"Execution log failed: {exc}", file=sys.stderr)

    result = {}
    with (output / "execution.jsonl").open("x", encoding="utf-8") as stream:
        worker = Thread(target=write)
        worker.start()
        try:
            result = send(record)
            record("result", result)
            return result
        except (Exception, KeyboardInterrupt) as exc:
            record("error", dict(type=type(exc).__name__, message=str(exc)))
            raise
        finally:
            events.put(None)
            worker.join()
            path = output / "experiment.json"
            if path.is_file():
                try:
                    info = json.loads(path.read_text())
                    if not isinstance(info, dict) or not info.get("run_id"):
                        raise ValueError("missing run_id")
                    motion = result.get("motion_result", {})
                    counts.setdefault("execution_outcome", result.get("episode_outcome", "sender_error"))
                    counts.update(motion_status=motion.get("status"),
                                  stop_reason=motion.get("reason") or result.get("rejection_reason"))
                    update_csv(output, info, counts)
                except (OSError, ValueError, TypeError) as exc:
                    print(f"Cannot read {path}: {exc}", file=sys.stderr)


def _track_distance(totals, record):
    progress = record.get("episode") or {}
    distance = progress.get("distance_m")
    if progress.get("completed_intervals") and distance is not None:
        totals["last_tcp_distance_m"] = distance
        minimum = totals.get("minimum_tcp_distance_m")
        if minimum is None or distance < minimum:
            totals["minimum_tcp_distance_m"] = distance


def write_frame(log, record, decisions):
    """Flush before accounting so the sender sees the same rows as before."""
    print(json.dumps(record, allow_nan=False), file=log, flush=True)
    if decisions is not None and decisions.episode.task == "reach":
        _track_distance(decisions.episode.distances, record)


def reach_distances(output, data):
    # Only older trials lack the fields. Null means no post-action observation.
    path = output / "frames.jsonl"
    if "minimum_tcp_distance_m" not in data and path.is_file():
        data = {}
        with path.open(encoding="utf-8") as frames:
            for line in frames:
                try:
                    _track_distance(data, json.loads(line))
                except ValueError:
                    continue
    return data.get("minimum_tcp_distance_m"), data.get("last_tcp_distance_m")


def matching_report(messages, motion, timeout=1.0):
    """Only wait after a failed motion, never on a live action path."""
    if motion.get("status") != "failed":
        return None
    deadline = time.monotonic() + timeout
    while True:
        for _ in range(len(messages)):
            try:
                payload = json.loads(messages.popleft())
                if (all(payload[key] == motion[key] for key in ("session_id", "command_sequence", "timestamp_ns"))
                        and isinstance(payload["report"], str)):
                    return payload["report"]
            except (KeyError, TypeError, ValueError):
                continue
        if time.monotonic() >= deadline:
            return None
        time.sleep(.02)


def print_summary(output, result=None, report=None):
    """Report evaluation and execution separately, even on a partial run."""
    result = result or {}
    motion = result.get("motion_result") or {}
    reason = motion.get("reason") or result.get("rejection_reason")
    try:
        data = json.loads((output / "episode.json").read_text(encoding="utf-8"))
        complete = (data.get("evaluation_complete") is True
                    and result.get("episode_outcome", "horizon") in ("success", "horizon"))
        label = {True: "SUCCESS", False: "FAILURE", None: "INCOMPLETE"}
        verdict = label[data.get("task_success") if complete else None]
        steps = data.get("executed_steps")
        if steps is None and type(result.get("task_steps_remaining")) is int and data.get("horizon"):
            steps = (result.get("stop_step") or data["horizon"]) - result["task_steps_remaining"]

        def flag(name):
            return {True: "yes", False: "no", None: "unknown"}[data.get(name)]

        lines = [f"=== {data.get('task', 'Policy').upper()}  |  {verdict}  ===",
                 f"Goal reached {flag('episode_success')}    At goal on final step {flag('final_success')}    "
                 f"First successful step {data.get('first_success_step') or '-'}",
                 f"Executed steps {steps if steps is not None else '-'}/{data.get('horizon', '-')}    "
                 f"Observations at goal {data.get('success_steps', 0)}/{data.get('observed_steps', 0)}"]
        if data.get("success_ratio") is not None:
            lines[-1] += f" ({data['success_ratio']:.1%})"
        if data.get("post_success_steps") is not None:
            lines.append(f"Confirmed at step {data.get('success_confirmed_step') or '-'}    "
                         f"Stop limit {data['step_limit']}    Post-success budget {data['post_success_steps']}")
        if data.get("task") == "reach":
            minimum, last = reach_distances(output, data)
            if minimum is not None and last is not None:
                lines.append(f"Minimum TCP distance {minimum*1000:.2f} mm    Last TCP distance {last*1000:.2f} mm")
        if "pause_count" in data:
            lines.append(f"Pauses {data['pause_count']}    Recoveries {data['recovery_count']}    "
                         f"Total pause time {data['pause_duration_s']:.2f} s")
        reason = reason or data.get("error") or data.get("status")
    except (OSError, ValueError, TypeError, KeyError, AttributeError) as exc:
        lines = ["=== Policy  |  INCOMPLETE  ===", f"Evaluation unavailable  {exc}"]
    if (output / "setup.json").is_file():
        try:
            setup = json.loads((output / "setup.json").read_text(encoding="utf-8"))
            if "placement" in setup:
                lines.append(setup["placement"]["message"])
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            lines.append("Placement report unavailable")
    if reason:
        lines.append(f"Stop reason  {reason}")
    if motion.get("detail"):
        lines.append(f"Controller detail  {motion['detail']}")
    if motion.get("status") == "failed":
        lines.append(f"Controller session  {motion.get('session_id', '-')}")
        lines.append(report or "Threshold report unavailable. Check the matching Opti contact log.")
    for name in ("raw.mp4", "overlay.mp4"):
        path = output / name
        if path.is_file() and path.stat().st_size > 0:
            lines.append(f"Video {name}  {path.stat().st_size/1e6:.2f} MB")
    lines.append(f"Output directory {output}")
    print("\n" + "\n".join(lines), flush=True)
    try:
        (output / "summary.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    except OSError as exc:
        print(f"Cannot save summary: {exc}", file=sys.stderr)
