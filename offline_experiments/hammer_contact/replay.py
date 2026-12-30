"""Offline screening of recorded Hammer descents. No robot, ROS or motion calls."""
import argparse
import csv
import json
from pathlib import Path
import sys


sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from panda_deployment.motion_warnings import DescentScreen, finite


def screen(samples, force_n, gap_mm=5, speed_mm_s=5):
    detector = DescentScreen(force_n, gap_mm, speed_mm_s)
    hits = []
    for i, row in enumerate(samples):
        vz = detector.observe(row)
        if detector.stopped:
            return hits, i
        if vz is not None:
            hits.append((i, vz))
    return hits, None


def report(trace, drop_one=False):
    samples = trace["samples"]
    if not samples or not trace["policy"].startswith("panda-hammer-"):
        raise ValueError("Expected a non-empty Hammer contact trace")
    for threshold in (None, 5, 8, 10, 12, 15, 20):
        hits, stop = screen(samples, threshold)
        end = samples[stop] if stop is not None else {}
        reflex = "cartesian_reflex" in (end.get("current_errors") or [])
        i, vz = hits[0] if hits else (None, None)
        first = samples[i] if hits else {}
        result = dict(force_n=threshold if threshold else "position_only",
                      first_sample=i, sequence=first.get("command_sequence"), matching_samples=len(hits),
                      fz_n=None, gap_mm=None, vz_mm_s=None, reflex_sample=stop if reflex else None,
                      device_lead_ms=None, host_lead_ms=None)
        if hits:
            result.update(fz_n=round(first["O_F_ext_hat_K"][2], 3),
                          gap_mm=round(first["tcp_z_error_mm"], 3), vz_mm_s=round(vz, 3))
            if reflex and finite(end.get("robot_ms")) and end["robot_ms"] > first["robot_ms"]:
                result["device_lead_ms"] = end["robot_ms"] - first["robot_ms"]
                result["host_lead_ms"] = round((end["monotonic_ns"]-first["monotonic_ns"])/1e6, 3)
        if drop_one and reflex and finite(end.get("robot_ms")):
            leads = []
            for j in range(stop):
                reduced = samples[:j] + samples[j+1:]
                matches, _ = screen(reduced, threshold)
                if matches:
                    leads.append(end["robot_ms"] - reduced[matches[0][0]]["robot_ms"])
            result.update(drop_trials=stop, drop_misses=stop-len(leads),
                          min_detected_lead_ms=min(leads, default=None))
        yield result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--drop-one", action="store_true", help="omit one pre-reflex sample per trial")
    args = parser.parse_args()
    rows = list(report(json.loads(args.trace.read_text()), args.drop_one))
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0].keys())
    writer.writeheader()
    writer.writerows(rows)
