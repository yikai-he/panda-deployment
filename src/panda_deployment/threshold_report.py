"""Read-only comparisons over the retained contact window, never a stop decision."""
import math

from .franky_motion import orientation_error
from .gripper import ROBOTIQ_ACK_TIMEOUT_NS


def threshold_report(meta, rows):
    lines = ["=== THRESHOLD DIAGNOSTICS ===",
             f"Controller reason  {meta['reason']}    Stop confirmed  {meta['stop_confirmed']}",
             f"Recorded window  {len(rows)} samples including {len(rows)-meta['summary_index']} after summary",
             "Absolute peaks and configured limits. Observations do not establish the stop cause."]
    for name in ("failure_detail", "sdk_exception"):
        if meta.get(name):
            lines.append(f"{name}  {meta[name]}")
    for field in ("current_errors", "last_motion_errors"):
        errors = sorted({e for r in rows for e in r.get(field) or ()})
        lines.append(f"{field}  " + (", ".join(errors) or
                     ("none observed" if any(r.get(field) is not None for r in rows) else "unavailable")))

    def compare(label, value, limit, unit):
        if value is None:
            lines.append(f"{label:<19} unavailable")
            return
        excess = value - limit
        status = f"EXCEEDED by {excess:.4g} {unit}" if excess > 0 else (
            "AT LIMIT" if excess == 0 else "below")
        lines.append(f"{label:<19} {value:9.4f} / {limit:g} {unit}   {status}")

    for field, labels, limit, unit in (
        ("O_F_ext_hat_K", ["Force O " + axis for axis in "XYZ"], meta["force_threshold"], "N"),
        ("K_F_ext_hat_K", ["Force K " + axis for axis in "XYZ"], meta["force_threshold"], "N"),
        ("tau_ext_hat_filtered", [f"Joint J{j}" for j in range(1, 8)], meta["torque_threshold"], "Nm"),
    ):
        for index, label in enumerate(labels):
            value = meta["peak_abs"][field][index]
            compare(label, value, limit, unit)
            if value is not None and value > limit:
                for i, row in enumerate(rows):
                    vector = row.get(field)
                    if vector and vector[index] is not None and abs(vector[index]) > limit:
                        stage = "post-summary" if i >= meta["summary_index"] else "before summary"
                        lines[-1] += f"  first observed {row['relative_ms']:+.2f} ms ({stage})"
                        break
    for field in ("cartesian_contact", "cartesian_collision", "joint_contact", "joint_collision"):
        axes = ("X", "Y", "Z", "Rx", "Ry", "Rz") if field.startswith("cartesian") else range(1, 8)
        hits = [str(a) for a, v in zip(axes, meta["peak_abs"][field]) if v]
        if hits:
            lines.append(f"{field}  " + ", ".join(hits))

    limits = meta.get("motion_limits")
    if limits:
        speeds, angles = [], []
        previous = None
        origin = meta.get("start_xyzw")
        for r in rows:
            t, xyz = r["robot_ms"], r["ee_base_m"]
            if t is None or xyz is None:
                previous = None
            elif previous is None or t != previous[0]:
                if previous and t > previous[0]:
                    speeds.append(math.dist(xyz, previous[1]) * 1000 / (t - previous[0]))
                previous = t, xyz
            if origin is not None and r["ee_xyzw"]:
                angles.append(math.degrees(orientation_error(origin, r["ee_xyzw"])))
        compare("EE speed (est.)", max(speeds, default=None), limits["speed_m_s"], "m/s")
        compare("EE tracking", max((r["tracking_mm"] for r in rows if "tracking_mm" in r),
                                   default=None), limits["tracking_mm"], "mm")
        compare("EE rotation", max(angles, default=None), limits["angle_deg"], "deg")
        for key, label, bounds in (("ee_base_m", "EE", limits["ee"]),
                                   ("commanded_base_m", "Commanded EE", limits["ee"]),
                                   ("tcp_base_m", "TCP", limits["tcp"])):
            points = [r[key] for r in rows if r.get(key) is not None]
            if not points or not bounds:
                lines.append(f"{label} workspace  unavailable")
                continue
            violations = []
            for axis, values, lo, hi in zip("XYZ", zip(*points), *bounds):
                for v in (min(values), max(values)):
                    if v < lo or v > hi:
                        violations.append(f"{axis} {v*1000:.3f} outside [{lo*1000:g}, {hi*1000:g}] mm"
                                          f" by {max(lo-v,v-hi)*1000:.4g} mm")
            lines.append(f"{label} workspace  " + (" | ".join(dict.fromkeys(violations)) or "within bounds"))
    for event in meta.get("gripper_events", ()):
        if event["event"] in ("robotiq_ack_timeout", "robotiq_echo_lost"):
            lines.append(f"{event['event']}  rPR={event.get('rPR')} gPR={event.get('gPR')}"
                         f" elapsed={event.get('elapsed_ms')} ms  ack deadline={ROBOTIQ_ACK_TIMEOUT_NS/1e6:g} ms")
    return "\n".join(lines)
