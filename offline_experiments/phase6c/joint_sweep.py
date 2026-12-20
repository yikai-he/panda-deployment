"""Offline v/a/j factorial comparison. No hardware configuration output."""
import csv
from dataclasses import replace
from itertools import product
import math
from pathlib import Path
import subprocess
import sys

from check_reach import assess
from panda_deployment.franky_motion import FRANKY_CARTESIAN_AXIS_LIMITS, Limits


def evaluate(probe, limits, labels, axes):
    raw = subprocess.check_output([str(probe), *map(str, axes), "--p1"], text=True, timeout=15)
    data = list(csv.DictReader(raw.splitlines()))
    rows = {r["case"]: r for r in data}
    groups = {name: [rows[f"{name}{i}"] for i in range(1,9)] for name in ("x","diag","reverse","stop","zero")}
    if len(data) != 40:
        raise ValueError("unexpected probe row count")
    for name in ("x", "diag"):
        for before, after in zip(groups[name], groups[name][1:]):
            for first, last in (("v0_x","v125_x"), ("a0_x","a125_x")):
                if after[first] != before[last]:
                    raise ValueError("discontinuous state")
    dyn = replace(limits.dynamics, velocity_m_s=axes[0]*math.sqrt(3),
                  acceleration_m_s2=axes[1]*math.sqrt(3), jerk_m_s3=axes[2]*math.sqrt(3))
    # Freeze the original measured supervision even for legacy implicit limits.
    ref = replace(limits, dynamics=dyn, measured_ee_speed_limit_m_s=limits.max_speed)
    result = assess(ref, groups["diag"]+groups["reverse"])
    def peak(group, key):
        return max(float(row[key]) for row in groups[group])
    # Equal-axis diagonal: resultant peak excursion from the switch point.
    return dict(vaj=labels, axis_v=axes[0], axis_a=axes[1], axis_j=axes[2],
                first_x_mm=float(rows["x1"]["planned_mm"]),
                x_1s_mm=sum(float(r["dx_mm"]) for r in groups["x"]),
                first_diag_mm=float(rows["diag1"]["planned_mm"]),
                diag_peak_v=result["peak_planned_speed_m_s"],
                diag_peak_a=max(peak("diag","peak_a"), peak("reverse","peak_a")),
                diag_peak_j=max(peak("diag","peak_j"), peak("reverse","peak_j")),
                peak_gap_mm=result["peak_target_distance_mm"], margin_mm=result["target_margin_mm"],
                max_hold_ms=result["max_hold_ms"], reverse_ms=peak("reverse","negative_v_ms"),
                zero_peak_mm=math.sqrt(3)*peak("zero","forward_mm"),
                stop_peak_mm=math.sqrt(3)*peak("stop","forward_mm"),
                stop_hold_ms=peak("stop","hold_ms"),
                conflicts="|".join(c for c in result["conflicts"] if "workspace" not in c))


def main(probe, config):
    limits = Limits.load(config, require_approved_dynamics=True, reach_only=True)
    levels = dict(S=limits.dynamics.planner_axis_limits,
                  M=tuple(.05*x for x in FRANKY_CARTESIAN_AXIS_LIMITS), F=FRANKY_CARTESIAN_AXIS_LIMITS)
    for choices in product(levels, repeat=3):
        row = evaluate(probe, limits, "".join(choices), tuple(levels[c][i] for i,c in enumerate(choices)))
        if choices == ("S","S","S"):
            writer = csv.DictWriter(sys.stdout, fieldnames=row, lineterminator="\n")
            writer.writeheader()
        writer.writerow({k:round(v,9) if isinstance(v,float) else v for k,v in row.items()})


if __name__ == "__main__":
    main(*(Path(x).resolve() for x in sys.argv[1:]))
