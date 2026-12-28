#!/usr/bin/env python3
"""Compare position estimators on one recorded episode or synthetic trajectory."""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from dataclasses import dataclass, replace
from itertools import groupby
from pathlib import Path

import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "src"))

from panda_deployment.perception.kalman import KalmanSettings, PositionEstimate, PositionKalmanFilter
from panda_deployment.perception.state_estimation import REGISTRATION_STATUSES, load_settings, settings_record


SCENARIOS = ("clean", "random-dropout", "occlusion", "noise", "outliers", "drift", "reregistration", "mixed")
METHODS = ("raw", "last_valid", "constant_velocity", "kalman", "kalman_gated")


@dataclass(frozen=True)
class Sample:
    stream: tuple[str, int, str]
    number: int
    stamp: int | None
    status: str
    position: np.ndarray | None
    raw: np.ndarray | None
    truth: np.ndarray | None = None
    faults: tuple[str, ...] = ()

    @property
    def key(self) -> tuple[str, int, int]:
        return self.stream[0], self.stream[1], self.number


def xyz(values) -> np.ndarray:
    position = np.asarray(values, dtype=float)
    if position.shape != (3,) or not np.isfinite(position).all():
        raise ValueError("a valid position must be finite XYZ in metres")
    return position


def read_samples(path: Path) -> list[Sample]:
    rows = []
    with path.open(encoding="utf-8", newline="") as stream:
        is_csv = path.suffix.lower() == ".csv"
        for row in csv.DictReader(stream) if is_csv else map(json.loads, stream):
            if is_csv:
                valid = row["valid"].lower() in ("true", "1")
                fields = [row[name] for name in ("T03", "T13", "T23")] if valid else None
                status = row["status"]
            elif "raw_pose_valid" in row:
                fields = row["raw_position_m"] if row["raw_pose_valid"] else None
                status = row["raw_pose_status"]
            else:
                fields = np.asarray(row["T_camera_object"])[:3, 3] if row["valid"] else None
                status = row["status"]
            stamp = row["timestamp_ns"]
            stamp = int(stamp) if is_csv and stamp else stamp
            if stamp == "":
                stamp = None
            if stamp is not None and (type(stamp) is not int or not 0 <= stamp < 2**63):
                raise ValueError("recorded timestamps must be nonnegative integer nanoseconds or empty")
            position = None if fields is None else xyz(fields)
            identity = (row["frame_id"], int(row.get("stream_epoch", 0)), row["object_id"])
            rows.append(Sample(identity, int(row["frame_number"]), stamp, status, position, position))
    if not rows:
        raise ValueError("the measurement file is empty")
    return rows


def add_ground_truth(samples: list[Sample], path: Path) -> list[Sample]:
    truth = {}
    with path.open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            key = row["frame_id"], int(row["stream_epoch"]), int(row["frame_number"])
            if key in truth:
                raise ValueError(f"duplicate ground-truth key {key}")
            truth[key] = xyz([row["x_m"], row["y_m"], row["z_m"]])
    keys = {sample.key for sample in samples}
    if len(keys) != len(samples) or keys != truth.keys():
        raise ValueError("independent ground truth must match each source frame exactly once")
    return [replace(sample, truth=truth[sample.key]) for sample in samples]


def synthetic_samples(seed: int) -> list[Sample]:
    rng = np.random.default_rng(seed)
    times = np.r_[0, np.cumsum(rng.uniform(0.022, 0.044, 420))]
    # Omit camera frames without inventing timestamps for the omitted observations.
    omitted = rng.choice(np.arange(1, len(times) - 1), 32, replace=False)
    rows = []
    for frame, t in enumerate(times):
        if frame in omitted:
            continue
        x = 0.04 + 0.09 * np.clip(t - 2, 0, 2) - 0.07 * np.clip(t - 7, 0, 1)
        y = -0.03 + 0.03 * np.clip(t - 4.5, 0, 1.5)
        p = np.array([x, y, 0.82])
        rows.append(Sample(("synthetic_camera", 0, "red_cube"), frame, round(float(t) * 1e9),
                           "registered" if frame == 0 else "tracked", p, p, p))
    return rows


def inject(samples: list[Sample], args: argparse.Namespace) -> list[Sample]:
    scenario = args.scenario
    if scenario == "clean":
        return samples
    rng = np.random.default_rng(args.seed + 1)
    durations = args.occlusion_seconds or [0.10, 0.25, 0.55]
    rows = []
    for _, group in groupby(samples, key=lambda sample: sample.stream):
        segment = list(group)
        if scenario in ("occlusion", "drift", "mixed"):
            stamps = [sample.stamp for sample in segment]
            if None in stamps or any(b <= a for a, b in zip(stamps, stamps[1:])) or len(stamps) < 2:
                raise ValueError("timed fault injection requires increasing timestamps within each stream")
            times = [(stamp - stamps[0]) / 1e9 for stamp in stamps]
            length = times[-1]
            windows = list(zip(np.linspace(0.18, 0.68, len(durations)) * length, durations))
        last_dropout = -2
        reregistration_injected = False
        for i, sample in enumerate(segment):
            p, status, faults = sample.position, sample.status, []
            if p is None or i == 0:
                rows.append(sample)
                continue
            if scenario in ("occlusion", "mixed") and any(start <= times[i] < start + width for start, width in windows):
                rows.append(replace(sample, position=None, faults=("simulated_occlusion",)))
                continue
            if scenario in ("random-dropout", "mixed") and i > last_dropout + 1 and rng.random() < args.drop_probability:
                last_dropout = i
                rows.append(replace(sample, position=None, faults=("random_dropout",)))
                continue
            if scenario in ("noise", "mixed"):
                p = p + rng.normal(0, args.noise_std_m, size=3)
                faults.append("gaussian_noise")
            if scenario in ("drift", "mixed") and 0.42 <= times[i] / length < 0.79:
                fraction = min((times[i] / length - 0.42) / 0.22, 1)
                p = p + [0, args.drift_m * fraction, 0]
                faults.append("drift")
            if scenario in ("outliers", "mixed") and i % 53 == 19 and status not in REGISTRATION_STATUSES:
                axis = np.eye(3)[(i // 53) % 3]
                p = p + args.outlier_m * axis
                faults.append("translation_outlier")
            if scenario in ("reregistration", "mixed") and i >= 0.80 * len(segment) and not reregistration_injected:
                status = "reregistered"
                p = p + [args.registration_jump_m, 0, 0]
                faults.append("registration_jump")
                reregistration_injected = True
            rows.append(replace(sample, status=status, position=p, faults=tuple(faults)))
    return rows


class HoldBaseline:
    """Last measurement, optionally propagated with a two-measurement velocity."""

    def __init__(self, settings: KalmanSettings, velocity: bool) -> None:
        self.settings, self.use_velocity = settings, velocity
        self.reset()

    def reset(self) -> None:
        self.stamp = self.measured = self.position = None
        self.velocity = np.zeros(3)

    def step(self, sample: Sample) -> PositionEstimate:
        stamp = sample.stamp
        if stamp is None or (self.stamp is not None and stamp <= self.stamp):
            return PositionEstimate(stamp, measurement_status="timing_rejected")
        if ((self.stamp is not None and (stamp - self.stamp) / 1e9 > self.settings.max_dt_s)
                or (sample.position is not None and sample.status in REGISTRATION_STATUSES)):
            self.reset()
        self.stamp = stamp
        if sample.position is not None:
            if self.measured is not None and self.use_velocity:
                self.velocity = (sample.position - self.position) / ((stamp - self.measured) / 1e9)
            self.position, self.measured = sample.position, stamp
            return PositionEstimate(stamp, self.position, self.velocity, trusted=True, source="measurement",
                                    measurement_status="accepted", measurement_age_s=0)
        if self.position is None:
            return PositionEstimate(stamp)
        age = (stamp - self.measured) / 1e9
        return PositionEstimate(stamp, self.position + age * self.velocity, self.velocity,
                                trusted=age <= self.settings.max_prediction_age_s, source="prediction",
                                measurement_age_s=age)


def run_method(samples: list[Sample], name: str, settings: KalmanSettings) -> tuple[list[PositionEstimate], list[float]]:
    filter_ = None
    if name in ("kalman", "kalman_gated"):
        filter_ = PositionKalmanFilter(replace(settings, innovation_gating=name == "kalman_gated"))
    elif name != "raw":
        filter_ = HoldBaseline(settings, name == "constant_velocity")
    estimates, times = [], []
    stream = None
    for sample in samples:
        if sample.stream != stream and filter_ is not None:
            filter_.reset()
        stream = sample.stream
        started = time.perf_counter_ns()
        if filter_ is None:
            measured = sample.position is not None
            result = PositionEstimate(sample.stamp, sample.position, trusted=measured,
                                      source="measurement" if measured else "unavailable",
                                      measurement_status="accepted" if measured else "missing")
        elif isinstance(filter_, HoldBaseline):
            result = filter_.step(sample)
        elif sample.position is None:
            result = filter_.predict(sample.stamp)
        else:
            result = filter_.update(sample.position, sample.stamp, reinitialize=sample.status in REGISTRATION_STATUSES)
        times.append((time.perf_counter_ns() - started) / 1e6)
        estimates.append(result)
    return estimates, times


def stats(values) -> dict:
    if not len(values):
        return {"samples": 0, "mean": None, "p95": None, "max": None}
    return {"samples": len(values), "mean": float(np.mean(values)),
            "p95": float(np.percentile(values, 95)), "max": float(np.max(values))}


def errors(values: list[float]) -> dict | None:
    if not values:
        return None
    return {"samples": len(values), "rmse_m": float(np.sqrt(np.mean(np.square(values)))),
            "mae_m": float(np.mean(values))}


def lag_ms(samples: list[Sample], estimates: list[PositionEstimate]) -> int | None:
    """Fit time shift to independent moving XYZ ground truth on trusted samples."""
    shifts = np.arange(-250, 251, 5)
    costs = np.zeros(len(shifts))
    count = 0
    for _, group in groupby(zip(samples, estimates), key=lambda pair: pair[0].stream):
        pairs = list(group)
        if len(pairs) < 2 or any(s.truth is None or s.stamp is None for s, _ in pairs):
            continue
        t = np.array([(s.stamp - pairs[0][0].stamp) / 1e6 for s, _ in pairs])
        if np.any(np.diff(t) <= 0):
            continue
        truth = np.stack([s.truth for s, _ in pairs])
        speed = 1000 * np.linalg.norm(np.diff(truth, axis=0), axis=1) / np.diff(t)
        idx = [i for i in range(1, len(pairs)) if speed[i - 1] > 0.005 and pairs[i][1].trusted
               and pairs[i][0].position is not None and t[0] + 250 <= t[i] <= t[-1] - 250]
        if not idx:
            continue
        positions = np.stack([pairs[i][1].position_m for i in idx])
        for j, shift in enumerate(shifts):
            aligned = np.stack([np.interp(t[idx] - shift, t, axis) for axis in truth.T], axis=1)
            costs[j] += np.sum((aligned - positions) ** 2)
        count += len(idx)
    return int(shifts[np.argmin(costs)]) if count else None


def summarize(samples: list[Sample], estimates: list[PositionEstimate], times: list[float], *,
              synthetic: bool, assume_static: bool) -> dict:
    accuracy, missing_errors, differences, jitter = [], [], [], []
    uncertainty, predicted_uncertainty, recovery, blackout = [], [], [], []
    missing = available = missing_available = gap_episodes = recoveries = 0
    eligible_outlier = rejected_outlier = eligible_nominal = rejected_nominal = 0
    previous = None
    for sample, estimate in zip(samples, estimates, strict=True):
        same_stream = previous is not None and previous[0].stream == sample.stream
        if not same_stream:
            gap_open, gap_start, resumed = False, None, None
        is_missing = sample.position is None
        missing += is_missing
        available += estimate.trusted
        missing_available += is_missing and estimate.trusted
        if is_missing and not gap_open:
            gap_open, gap_start = True, sample.stamp
            gap_episodes += 1
        elif gap_open and not is_missing and resumed is None:
            resumed = sample.stamp
        if gap_open and not is_missing and estimate.trusted and estimate.measurement_status == "accepted":
            recoveries += 1
            if gap_start is not None and resumed is not None and sample.stamp is not None and gap_start <= resumed <= sample.stamp:
                recovery.append((sample.stamp - resumed) / 1e9)
                blackout.append((sample.stamp - gap_start) / 1e9)
            gap_open, gap_start, resumed = False, None, None
        if estimate.position_std_m is not None:
            uncertainty.append(estimate.position_std_m)
            if estimate.source == "prediction":
                predicted_uncertainty.append(estimate.position_std_m)
        if estimate.measurement_status in ("accepted", "gate_rejected"):
            rejected = estimate.measurement_status == "gate_rejected"
            if "translation_outlier" in sample.faults:
                eligible_outlier += 1
                rejected_outlier += rejected
            elif synthetic and not {"drift", "registration_jump"}.intersection(sample.faults):
                eligible_nominal += 1
                rejected_nominal += rejected
        if estimate.trusted:
            p = estimate.position_m
            if sample.truth is not None:
                error = float(np.linalg.norm(p - sample.truth))
                accuracy.append(error)
                if is_missing:
                    missing_errors.append(error)
            if sample.raw is not None:
                differences.append(float(np.linalg.norm(p - sample.raw)))
            if same_stream and previous[1].trusted:
                old_sample, old_estimate = previous
                static = assume_static or (sample.truth is not None and old_sample.truth is not None
                                            and np.array_equal(sample.truth, old_sample.truth))
                if static:
                    jitter.append(float(np.linalg.norm(p - old_estimate.position_m)))
        previous = sample, estimate
    return {
        "translation_error_vs_ground_truth": errors(accuracy),
        "missing_translation_error_vs_ground_truth": errors(missing_errors),
        "difference_from_unperturbed_raw_m": stats(differences),
        "static_jitter_step_m": stats(jitter),
        "estimate_availability": available / len(samples),
        "missing_estimate_availability": missing_available / missing if missing else None,
        "outlier_rejection_rate": rejected_outlier / eligible_outlier if eligible_outlier else None,
        "outlier_samples": eligible_outlier,
        "false_rejection_rate": rejected_nominal / eligible_nominal if eligible_nominal else None,
        "nominal_samples": eligible_nominal,
        "gap_episodes": gap_episodes, "unrecovered_gap_episodes": gap_episodes - recoveries,
        "recovery_after_measurements_resume_s": stats(recovery),
        "blackout_to_measurement_recovery_s": stats(blackout),
        "best_fit_motion_lag_ms": lag_ms(samples, estimates),
        "compute_ms": stats(times),
        "position_std_m": stats(uncertainty),
        "prediction_position_std_m": stats(predicted_uncertainty),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--synthetic", action="store_true", help="use metric ground truth with starts, stops and frame skips")
    source.add_argument("--input", type=Path, help="one poses.csv or live, policy or shadow JSONL episode")
    parser.add_argument("--ground-truth", type=Path, help="independent XYZ CSV with exact frame keys in the same frame")
    parser.add_argument("--assume-static", action="store_true", help="label a confirmed static recording for jitter metrics")
    parser.add_argument("--output", type=Path, required=True, help="new results directory")
    parser.add_argument("--state-estimation-config", type=Path, help="read filter parameters from a shadow YAML")
    parser.add_argument("--scenario", choices=SCENARIOS, default=None)
    parser.add_argument("--seed", type=int, default=2026)
    parser.add_argument("--drop-probability", type=float, default=0.07)
    parser.add_argument("--occlusion-seconds", type=float, nargs="+", default=None, help="blackout widths, default 0.10 0.25 0.55")
    parser.add_argument("--noise-std-m", type=float, default=0.005)
    parser.add_argument("--outlier-m", type=float, default=0.12)
    parser.add_argument("--drift-m", type=float, default=0.035)
    parser.add_argument("--registration-jump-m", type=float, default=0.06)
    args = parser.parse_args(argv)
    args.scenario = args.scenario or ("mixed" if args.synthetic else "clean")
    if args.synthetic and (args.ground_truth or args.assume_static):
        parser.error("synthetic motion already defines ground truth and static intervals")
    scales = (args.noise_std_m, args.outlier_m, args.drift_m, args.registration_jump_m)
    if (args.seed < 0 or not 0 <= args.drop_probability <= 1
            or any(not np.isfinite(v) or v < 0 for v in scales)
            or any(not np.isfinite(v) or v <= 0 for v in (args.occlusion_seconds or []))):
        parser.error("provide a nonnegative seed, probability in [0,1] and finite fault parameters")
    if args.output.exists() or args.output.is_symlink():
        parser.error("--output must be a new directory")
    _, settings = load_settings(args.state_estimation_config)
    samples = synthetic_samples(args.seed) if args.synthetic else read_samples(args.input)
    if args.ground_truth:
        samples = add_ground_truth(samples, args.ground_truth)
    samples = inject(samples, args)
    methods = {name: run_method(samples, name, settings) for name in METHODS}
    metrics = {
        "source": "synthetic_known_ground_truth" if args.synthetic else str(args.input.resolve()),
        "ground_truth": "synthetic" if args.synthetic else str(args.ground_truth.resolve()) if args.ground_truth else None,
        "scenario": args.scenario, "seed": args.seed, "frames": len(samples),
        "missing_measurements": sum(s.position is None for s in samples),
        "fault_counts": {key: sum(key in s.faults for s in samples) for key in sorted({k for s in samples for k in s.faults})},
        "fault_settings": {"drop_probability": args.drop_probability, "occlusion_seconds": args.occlusion_seconds or [0.10, 0.25, 0.55],
                           "noise_std_m": args.noise_std_m, "outlier_m": args.outlier_m,
                           "drift_m": args.drift_m, "registration_jump_m": args.registration_jump_m},
        "settings": settings_record(settings), "assume_static": args.assume_static,
        "methods": {name: summarize(samples, *data, synthetic=args.synthetic, assume_static=args.assume_static)
                    for name, data in methods.items()},
    }
    args.output.mkdir(parents=True, exist_ok=False)
    with (args.output / "trajectory.jsonl").open("x", encoding="utf-8") as stream:
        for i, sample in enumerate(samples):
            row = {"frame_id": sample.stream[0], "stream_epoch": sample.stream[1], "object_id": sample.stream[2],
                   "frame_number": sample.number, "timestamp_ns": sample.stamp, "status": sample.status, "faults": sample.faults}
            for key, value in (("measurement_m", sample.position), ("raw_position_m", sample.raw), ("ground_truth_m", sample.truth)):
                row[key] = None if value is None else value.tolist()
            row["estimates"] = {key: {**values[i].record(), "compute_ms": times[i]}
                                for key, (values, times) in methods.items()}
            stream.write(json.dumps(row, allow_nan=False) + "\n")
    (args.output / "metrics.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(args.output / "metrics.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
