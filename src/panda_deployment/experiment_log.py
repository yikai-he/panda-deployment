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
    info = dict(run_id=uuid.uuid4().hex, started_utc=datetime.now(timezone.utc).isoformat(),
                task=task, source=source, experiment=experiment, stage=stage, seed=seed,
                config_sha256={k: digest(v) for k, v in files.items() if v and Path(v).is_file()})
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
