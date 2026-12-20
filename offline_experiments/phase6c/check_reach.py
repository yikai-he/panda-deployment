"""Read-only lab-v3 Reach configuration and ideal diagonal reversal check."""
import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from panda_deployment.cartesian_home import HOME
from panda_deployment.franky_motion import Limits, STOP_WAIT_S


def assess(limits, rows):
    rows = list(rows)
    expected = {f"{kind}{i}" for i in range(1, 9) for kind in ("diag", "reverse")}
    if len(rows) != len(expected) or {r["case"] for r in rows} != expected:
        raise ValueError("expected the Phase 6C custom reversal probe")
    for row in rows:
        if not all(math.isclose(float(row[key]), bound, rel_tol=1e-8)
                   for key, bound in zip(("axis_v", "axis_a", "axis_j"), limits.dynamics.planner_axis_limits)):
            raise ValueError("probe axis limits do not match configuration")
    worst = max(rows, key=lambda r: float(r["peak_gap_mm"]))
    peak = float(worst["peak_gap_mm"])
    speed = max(float(r["peak_v"]) for r in rows)
    # Full target cube at the nominal MA orientation, before training bounds.
    clearance = min(min(x-lo, hi-x) for x, lo, hi in zip(HOME, limits.workspace_min, limits.workspace_max))
    margin = limits.target_error_limit_m * 1000 - peak
    hold_ms = max(float(r["hold_ms"]) for r in rows)
    conflicts = []
    if hold_ms > STOP_WAIT_S * 1000:
        conflicts.append("finite_last_target_exceeds_stop_wait")
    if clearance < 0:
        conflicts.append("home_outside_task_workspace")
    elif clearance < .020 - 1e-12:
        conflicts.append("full_action_outside_workspace_at_home")
    if limits.measured_ee_speed_limit_m_s is None:
        conflicts.append("implicit_measured_speed_limit")
    if speed > limits.max_speed + 1e-10:
        conflicts.append("planned_speed_above_measured_limit")
    if margin < 0:
        conflicts.append("active_target_error")
    return dict(offline_only=True, home_ee_base_m=HOME, home_clearance_mm=1000*clearance,
                planner_axis_limits_si=limits.dynamics.planner_axis_limits,
                measured_ee_speed_limit_m_s=limits.max_speed, peak_planned_speed_m_s=speed,
                max_hold_ms=hold_ms, worst_case=worst["case"], peak_target_distance_mm=peak,
                target_margin_mm=margin, conflicts=conflicts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("limits", type=Path)
    parser.add_argument("probe", type=Path)
    args = parser.parse_args()
    limits = Limits.load(args.limits, require_approved_dynamics=True, reach_only=True)
    data = subprocess.check_output([str(args.probe.resolve()), *map(str, limits.dynamics.planner_axis_limits)],
                                   text=True, timeout=15)
    result = assess(limits, csv.DictReader(data.splitlines()))
    print(json.dumps(result, indent=2, allow_nan=False))
    return int(bool(result["conflicts"]))


if __name__ == "__main__":
    sys.exit(main())
