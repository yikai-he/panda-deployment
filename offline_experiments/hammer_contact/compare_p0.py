"""One-step Hammer comparisons at recorded states. Never predict a new physical trajectory."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from tools.audit_lab_motion import execution


def compare(path):
    steps = []
    previous = None
    sessions = set()
    with execution(path) as (events, _):
        for event in events:
            if event["event"] != "receipt":
                continue
            r = event["data"]
            if not r.get("accepted"):
                continue
            sessions.add(r["session_id"])
            measured = r["submission_tcp_world_m"]
            commanded = r["commanded_tcp_world_m"]
            target = r["target_tcp_world_m"]
            # Keep the SAME applied world displacement (including clipping).
            # Substitute the sampled command for Franky's unlogged previous_command.
            shift = [(c-m)*1000 for c, m in zip(commanded, measured)]
            # Hammer World and Base share Z. Compare fixed-open and current
            # TCP at equal EE and equal TCP goal, not a second policy rollout.
            z_offset = (target[2] - r["target_ee_position_base_m"][2])*1000
            grip = r["target_robotiq_rpr"]
            if any(len(x) != 3 for x in (measured, commanded, target)) or not all(
                    math.isfinite(x) for x in (*shift, z_offset)):
                raise ValueError("Invalid Hammer pose")
            if not 0 <= grip <= 255:
                raise ValueError("Invalid gripper request")
            steps.append(dict(sequence=r["command_sequence"], dispatch=r["gripper_dispatch"],
                              relative_shift_mm=math.hypot(*shift), relative_dz_mm=shift[2],
                              tcp_offset_z_mm=z_offset, fixed_open_ee_shift_mm=z_offset + 60.25,
                              latest_sent=grip != previous, requested=grip,
                              active=r["active_robotiq_rpr"]))
            previous = grip
    if not steps or len(sessions) != 1:
        raise ValueError("Expected accepted receipts from exactly one Hammer session")
    return dict(run=path.stem, session=sessions.pop(), steps=steps)


def summary(steps):
    offsets = [s["tcp_offset_z_mm"] for s in steps]
    return dict(accepted=len(steps), dispatch=Counter(s["dispatch"] for s in steps),
                latest_sends=sum(s["latest_sent"] for s in steps),
                old_goal_mismatch=sum(s["active"] != s["requested"] for s in steps),
                intermediate_requests=sum(0 < s["requested"] < 255 for s in steps),
                mean_relative_shift_mm=sum(s["relative_shift_mm"] for s in steps)/len(steps),
                max_relative_shift_mm=max(s["relative_shift_mm"] for s in steps),
                max_abs_relative_dz_mm=max(abs(s["relative_dz_mm"]) for s in steps),
                max_abs_fixed_open_ee_shift_mm=max(abs(s["fixed_open_ee_shift_mm"]) for s in steps),
                offset_z_range_mm=[min(offsets), max(offsets)])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("hammer_runs", nargs="+", type=Path)
    runs = [compare(p) for p in parser.parse_args().hammer_runs]
    if len({r["session"] for r in runs}) != len(runs):
        parser.error("Duplicate Hammer session")
    for run in runs:
        run["summary"] = summary(run["steps"])
    print(json.dumps(dict(total=summary([s for r in runs for s in r["steps"]]), runs=runs),
                     indent=2, allow_nan=False))
