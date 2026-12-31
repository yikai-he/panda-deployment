"""Read-only Lab audit. Stream execution logs without extracting videos or importing the SDK."""
import argparse
from collections import Counter
from contextlib import contextmanager
import json
import math
from pathlib import Path
import re
from zipfile import ZipFile

# Fixed Lab reference for comparisons across historical logs, in SI units.
REFERENCE = {
    "actual_ee_speed_m_s": (0.040, 0.080),
    "measured_to_commanded_ee_m": (0.036, 0.045),
    "measured_to_target_ee_m": (0.036, 0.045),
}

CLIPS = {"training_target_bounds", "dynamic_tcp_workspace", "target_increment_budget"}
REFLEX = re.compile(r"\b(?:cartesian|joint)_reflex\b")


@contextmanager
def execution(path):
    if path.is_dir():
        score = path / "episode.json"
        with (path / "execution.jsonl").open("rb") as stream:
            yield map(json.loads, stream), json.loads(score.read_bytes()) if score.exists() else {}
    else:
        with ZipFile(path) as archive:
            files = [p for p in archive.infolist() if Path(p.filename).name == "execution.jsonl"]
            if len(files) != 1:
                raise ValueError(f"{path}: expected exactly one execution.jsonl")
            score = str(Path(files[0].filename).with_name("episode.json"))
            with archive.open(files[0]) as stream:
                yield map(json.loads, stream), json.loads(archive.read(score)) if score in archive.namelist() else {}


def trace_evidence(data):
    """First observations in file order. Do not infer the order inside a sample."""
    first = {}
    peak_tilt = peak_rotation = None
    origin = data.get("start_xyzw")
    for number, sample in enumerate(data["samples"], 1):
        for name in ("joint_contact", "cartesian_contact", "joint_collision", "cartesian_collision"):
            axes = [i for i, flag in enumerate(sample.get(name) or [], 1) if flag]
            if axes and name not in first:
                first[name] = dict(sample=number, robot_ms=sample.get("robot_ms"), axes=axes)
        for error in sample.get("current_errors") or []:
            if REFLEX.fullmatch(error) and error not in first:
                first[error] = dict(sample=number, robot_ms=sample.get("robot_ms"))
        tilt = sample.get("tilt_deg")
        if tilt is not None:
            peak_tilt = max(peak_tilt or 0, tilt)
        pose = sample.get("ee_xyzw")
        if origin is not None and pose is not None:
            if any(len(q) != 4 or not math.isclose(math.hypot(*q), 1, abs_tol=1e-5)
                   for q in (origin, pose)):
                raise ValueError("Invalid trace quaternion")
            dot = sum(a * b for a, b in zip(origin, pose))
            angle = math.degrees(2 * math.acos(min(1, abs(dot))))
            peak_rotation = max(peak_rotation or 0, angle)
    return dict(first_observed=first, peak_tilt_deg=peak_tilt, peak_rotation_from_start_deg=peak_rotation)


def contact_index(paths):
    index = {}
    for path in paths:
        data = json.loads(path.read_bytes())
        key = data["session"]
        if not key or key in index:
            raise ValueError(f"{path}: missing or duplicate contact session")
        samples = data["samples"]
        evidence = trace_evidence(data)
        index[key] = dict(file=path.name, stop_confirmed=data.get("stop_confirmed"),
                          sequences=sorted({s["command_sequence"] for s in samples
                                            if s.get("command_sequence") is not None}),
                          peak_abs_fz_n=max((abs(s["O_F_ext_hat_K"][2]) for s in samples
                                             if s.get("O_F_ext_hat_K")), default=None),
                          current_errors=sorted({e for s in samples for e in s.get("current_errors") or []}),
                          flags=[name for name in evidence["first_observed"] if not REFLEX.fullmatch(name)],
                          **evidence)
    return index


def classify(result, contact):
    motion = result.get("motion_result") or {}
    outcome = result.get("episode_outcome")
    reason = motion.get("reason") or result.get("rejection_reason")
    # Keep controller disposition separate from task scoring and trace-only evidence.
    if REFLEX.search(motion.get("detail") or "") or reason in ("joint_reflex", "cartesian_reflex"):
        return "hardware_reflex"
    if outcome in ("success", "horizon"):
        return "completed"
    if outcome == "manual_stop":
        return "manual_stop"
    if outcome == "perception_timeout" or reason == "perception_recovery_timeout":
        return "perception_failure"
    if outcome == "sender_lost":
        return "sender_lost"
    if reason == "motion_supervision_failed" and contact and any(
            REFLEX.fullmatch(e) for e in contact["current_errors"]):
        return "reflex_observed"
    if outcome in ("action_rejected", "motion_timeout") or reason in (
            "motion_supervision_failed", "tracking_error_limit", "task_action_rejected", "command_rejected"):
        return "controller_interruption"
    return outcome or "incomplete"


def audit(path, contacts):
    with execution(path) as (events, score):
        return summarize(path, events, score, contacts)


def summarize(path, events, score, contacts):
    sessions = set()
    result = {}
    counts, reasons = Counter(), Counter()
    peaks = {}
    bands = {key: dict(warning_threshold=warn, limit=limit, missing=0, normal=0,
                       warning_only=0, over_limit=0)
             for key, (warn, limit) in REFERENCE.items()}
    edits = []
    for row in events:
        event, data = row["event"], row["data"]
        if event not in ("receipt", "result"):
            continue
        for record in (data, data.get("motion_result") or {}):
            if record.get("session_id"):
                sessions.add(record["session_id"])
        if event == "result":
            if result:
                raise ValueError(f"{path}: multiple terminal results")
            result = data
            continue
        if data.get("accepted") is not True:
            counts["rejected"] += 1
            continue
        counts["accepted"] += 1
        counts["resumes"] += int(data.get("pause_duration_ms") is not None)
        counts["arm_submitted"] += int(data.get("arm_submitted") is True)
        for key, (warning, limit) in REFERENCE.items():
            value = data.get(key)
            if value is None:
                bands[key]["missing"] += 1
                continue
            if type(value) not in (float, int) or not math.isfinite(value) or value < 0:
                raise ValueError(f"{path}: invalid {key} at accepted step {counts['accepted']}")
            peaks[key] = max(peaks.get(key, 0), value)
            warn = value > warning if key == "actual_ee_speed_m_s" else value >= warning
            band = "over_limit" if value > limit else "warning_only" if warn else "normal"
            bands[key][band] += 1
        if data.get("target_limit_reasons") is None:
            counts["unknown_limits"] += 1
            continue
        flags = set(data["target_limit_reasons"])
        reasons.update(flags)
        if not flags & CLIPS:
            continue
        edit = dict(step=counts["accepted"], reasons=sorted(flags), submitted=data.get("arm_submitted"))
        delta, seed, target = (data.get(k) for k in (
            "requested_xyz_m", "submission_tcp_world_m", "target_tcp_world_m"))
        if delta and seed and target:
            edit.update(requested_z_mm=round(delta[2]*1000, 4),
                        target_delta_z_mm=round((target[2]-seed[2])*1000, 4))
        edits.append(edit)
    if len(sessions) > 1:
        raise ValueError(f"{path}: mixed controller sessions")
    session = next(iter(sessions), None)
    contact = contacts.get(session)
    motion = result.get("motion_result") or {}
    sequence = motion.get("command_sequence")
    if contact and sequence is not None and contact["sequences"] and sequence not in contact["sequences"]:
        raise ValueError(f"{path}: contact trace does not cover final command {sequence}")
    end = classify(result, contact)
    verdict = score.get("task_success") if end == "completed" and score.get("evaluation_complete") is True else None
    return dict(run=path.stem, session=session, termination=end,
                task_success=verdict, final_command=sequence,
                reason=motion.get("reason") or result.get("rejection_reason"), detail=motion.get("detail"),
                contact=contact, accepted=counts["accepted"], rejected=counts["rejected"],
                recorded_resumes=counts["resumes"],
                submitted=counts["arm_submitted"], missing_limit_info=counts["unknown_limits"],
                receipt_peaks=peaks, receipt_bands=bands, clipped=len(edits), reason_counts=reasons, edits=edits)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+", help="Lab output directories or individual ZIPs")
    parser.add_argument("--contacts", type=Path, nargs="+", default=[], help="Opti contact JSON files")
    args = parser.parse_args()
    contacts = contact_index(args.contacts)
    runs = [audit(p, contacts) for p in args.runs]
    sessions = [r["session"] for r in runs if r["session"]]
    if len(set(sessions)) != len(sessions):
        parser.error("Duplicate controller sessions: audit each historical episode separately")
    matched = set(sessions) & contacts.keys()
    print(json.dumps(dict(terminations=Counter(r["termination"] for r in runs),
                          accepted=sum(r["accepted"] for r in runs), clipped=sum(r["clipped"] for r in runs),
                          unmatched_contacts=sorted(set(contacts) - matched), runs=runs),
                     indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
