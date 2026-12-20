"""Measure sampled EE excursion from existing, synchronized records only."""
import argparse
import json
import math
from pathlib import Path


def position(p):
    if (not isinstance(p, list) or len(p) != 3 or
            not all(type(v) in (float, int) and math.isfinite(v) for v in p)):
        raise ValueError("invalid base EE XYZ")
    return p


def measure(episode, trace):
    stop = episode.get("stop_feedback")
    session = episode.get("controller_session_id")
    if not session or not stop or episode.get("stop_confirmed") is not True:
        raise ValueError("missing confirmed stop and matching session")
    first, last = stop["start_robot_ms"], stop["idle_robot_ms"]
    if type(first) is not int or type(last) is not int or last <= first + 1:
        raise ValueError("missing stop interval")
    start = position(stop["before_ee_m"])
    previous = None
    peak = path = 0.
    expected = first
    for sample in trace:
        t = sample["robot_time_ms"]
        if sample["controller_session_id"] != session or type(t) is not int:
            raise ValueError("wrong session or timestamp")
        if not first <= t <= last:
            continue
        if t != expected:
            raise ValueError("need consecutive 1 ms feedback without duplicates")
        p = position(sample["ee_base_m"])
        if previous is None and math.dist(p, start) > 1e-6:
            raise ValueError("start position mismatch")
        if previous is not None:
            path += math.dist(previous, p)
        peak = max(peak, math.dist(start, p))
        previous = p
        expected += 1
    if expected != last + 1 or math.dist(previous, position(stop["idle_ee_m"])) > 1e-6:
        raise ValueError("missing or inconsistent Idle sample")
    return dict(sample_count=last-first+1, sampled_peak_excursion_mm=1000*peak,
                sampled_path_mm=1000*path, net_mm=1000*math.dist(previous, start))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path, help="single Panda episode JSON object")
    parser.add_argument("trace", type=Path, help="same-session 1 ms EE samples, JSONL")
    args = parser.parse_args()
    with args.trace.open() as stream:
        print(json.dumps(measure(json.loads(args.episode.read_text()), map(json.loads, stream)), indent=2))
