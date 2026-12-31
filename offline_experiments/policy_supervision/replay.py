"""Vectorized shadow probes; state advancement belongs exclusively to the simulation."""

from dataclasses import replace
import json
import math
import numpy as np
from offline_experiments.position_supervision import baseline as A, analysis as prior
from offline_experiments.position_supervision.scenarios import cap
from offline_experiments.motion import load_offline, push_increment_m, task_target_speed_m_s
from panda_deployment.control_protocol import RobotMeasurement
from .common import HERE, CFG

SOURCE = HERE.parent / "position_supervision/config.json"
BASE = json.loads(SOURCE.read_text())
LIMIT = load_offline(SOURCE)
L = LIMIT.translation_budget_m
if not (L == LIMIT.initial_displacement_limit_m == LIMIT.tracking_error_limit_m == LIMIT.target_error_limit_m):
    raise ValueError("Phase 3B frozen shadow probes require equal position limits")
DIRECTIONS = ["X", "-X", "Y", "-Y", "Z", "-Z", "XYZ", "random", "aligned", "opposite", "orthogonal"]
CASES = [(0, "none")] + [(b, k) for b in CFG["bias_mm"][1:] for k in DIRECTIONS]
NAMES = [
    "ok",
    "workspace_state",
    "active_target",
    "authorization",
    "budget",
    "workspace_segment",
    "tracking",
]
norm = lambda a: np.linalg.norm(a, axis=-1)


def unit(x):
    return x / np.maximum(norm(x)[..., None], 1e-14)


def bias_vectors(delta, row):
    fixed = unit(np.array(list(BASE["directions"].values()), float))
    random = unit(np.random.default_rng(CFG["rng"] + row).normal(size=3))
    fixed = np.broadcast_to(np.vstack([fixed, random])[:, None, :], (8, len(delta), 3))
    a = unit(delta)
    perp = unit(np.cross(a, np.eye(3)[np.argmin(abs(a), axis=1)]))
    dirs = np.concatenate([fixed, a[None], -a[None], perp[None]])
    dirs[8:, norm(delta) < 1e-12] = np.nan
    return np.concatenate(
        [np.zeros((1, len(delta), 3))] + [dirs * (b / 1000) for b in CFG["bias_mm"][1:]]
    )


def positions(task, tcp):
    ad = A.adapter(task.title())
    # Inverse of the smoke calibration, constant EE orientation as in Phase 3A.
    return (
        tcp.astype(float) @ ad.base_from_world[:3, :3].T
        + ad.base_from_world[:3, 3]
        - ad.tcp_offset_in_ee
    )


def targets(task, m, actions, hz):
    ad = A.adapter(task.title())
    push = task == "push"
    step = push_increment_m(LIMIT, round(1e9 / hz)) if push else None
    t = []
    rate = []
    box = []
    for j, (pos, a) in enumerate(zip(m, actions)):
        state = RobotMeasurement(j + 1, pos.tolist(), A.Q, (0.0,) * 7, (0.0,) * 7, None, None)
        cand = ad.preview(
            a,
            measurement=state,
            commanded_orientation=A.Q,
            require_seed_in_bounds=push,
            allow_stationary=True,
            max_increment_m=step,
        )
        t.append(cand.candidate_ee_target_base_m)
        rate.append(cand.target_rate_limited)
        box.append(cand.training_target_clipped)
        ad.accept(cand)  # reference path ONLY, independent of all admission scenarios
    target = np.array(t)
    delta = target - (np.vstack([m[0], target[:-1]]) if push else m)
    return target, delta, np.array(rate), np.array(box)


def first(mask):
    return np.where(mask.any(-1), mask.argmax(-1), mask.shape[-1])


def shadow(task, m, t, c, workspace):
    """Point probes plus first-stop prefix; preserve strict comparisons near L."""
    track = norm(m - c)
    plan = norm(t - c)
    gap = norm(m - t)
    B = track + plan
    old = np.r_[0.0, norm(m[1:] - t[:-1])]
    for k, j in np.argwhere(abs(B - L) < 1e-12):
        # No tolerance in decisions: math.hypot/dist just as in check_translation.
        B[k, j] = math.hypot(*(t[j] - c[k, j])) + math.dist(m[j], c[k, j])
    for j in np.flatnonzero(abs(old - L) < 1e-12):
        old[j] = math.dist(m[j], t[j - 1])
    issue = np.zeros(B.shape, np.int8)
    if workspace:
        inside = lambda x: ((x >= LIMIT.workspace_min) & (x <= LIMIT.workspace_max)).all(-1)
        issue[~(inside(m) & inside(c) & inside(t) & inside(m + (t - c)))] = 5
    issue[B > L] = 4
    if math.dist(t[0], m[0]) > L:
        issue[:, 0] = 3
    stops = issue.copy()
    stops[:, old > L] = 2
    if task == "reach":
        stops[:, 1:][track[:, 1:] > L] = 6
    if workspace:
        stops[:, ~inside(m)] = 1
    valid = np.isfinite(B)
    issue[~valid] = -1
    stops[~valid] = -1
    end = first(stops != 0)
    return dict(budget=B, track=track, plan=plan, gap=gap, old=old, issue=issue, stops=stops, end=end)


def verify_prefix(task, m, t, c, s, workspace):
    """Scalar Phase 3A cross-check on every first outcome including public reason mapping."""
    limits = (
        LIMIT
        if workspace
        else replace(LIMIT, workspace_min=(-math.inf,) * 3, workspace_max=(math.inf,) * 3)
    )
    reasons = []
    for i, j in enumerate(s["end"]):
        if j == len(t):
            reasons.append("none")
            continue
        if s["stops"][i, j] < 0:
            reasons.append("undefined_direction")
            continue
        pre = A.supervision(
            task.title(), m[j], c[i, j], m[0], t[j - 1] if j else None, (0.0,) * 3, limits
        )
        r, under = A.admission(task.title(), m[j], c[i, j], t[j], None if j else m[0], limits)
        assert bool(pre) == (s["stops"][i, j] in (1, 2, 6)) and (pre or under)
        reasons.append(pre or r)
    return np.array(reasons)


def accepted_target(t, end):
    # Exclusive: first rejected/blocked action never changes the last accepted target.
    out = np.full_like(t, np.nan)
    if end:
        out[:end] = t[:end]
        out[end:] = t[end - 1]
    return out


def phase(task, d):
    o = d["obs"]
    a = d["xyz"].astype(float)
    n = norm(a)
    k = first(d["success"]).item()
    dots = np.r_[np.nan, (unit(a)[1:] * unit(a)[:-1]).sum(-1)]
    dots[(n < 1e-6) | (np.r_[0, n[:-1]] < 1e-6)] = np.nan
    rev = dots < 0
    axes = np.r_[False, ((a[1:] * a[:-1] < 0) & (abs(a[1:]) > 1e-6) & (abs(a[:-1]) > 1e-6)).any(-1)]
    if task == "reach":
        distance = norm(o[:, :3] - d["goal"])
        label = np.select(
            [distance <= 0.06, distance <= 0.10, distance >= 0.20],
            ["final_adjustment", "near_goal", "initial_approach"],
            "main_movement",
        )
    else:
        distance = norm(o[:, 4:6] - d["goal"][:, :2])
        contact = d["contact"][:, 11] > 0
        progress = distance - d["distance"]
        label = np.select(
            [
                contact & (progress > 0.0001),
                contact,
                distance <= 0.06,
                norm(o[:, 4:7] - o[:, :3]) <= 0.07,
            ],
            ["active_push", "side_contact", "near_goal", "precontact_proxy"],
            "approach",
        )
    label[np.arange(len(n)) > k] = "post_success"
    return distance, label, rev, axes, dots, k


def observe(task, d, row):
    hz = CFG[task]["hz"]
    m = positions(task, d["tcp"])
    t, delta, rate, box = targets(task, m, d["action"], hz)
    c = m - bias_vectors(delta, row)
    distance, label, rev, axes, dots, k = phase(task, d)
    sim = positions(task, d["after"])
    req = d["requested"].astype(float) @ A.adapter(task.title()).base_from_world[:3, :3].T
    return dict(
        m=m,
        t=t,
        delta=delta,
        rate=rate,
        box=box,
        c=c,
        distance=distance,
        label=label,
        rev=rev,
        axes=axes,
        dots=dots,
        k=k,
        sim=sim,
        req=req,
    )


def schemes(task, z, s, index):
    rows = []
    for j, (m, c, t, delta) in enumerate(zip(z["m"], z["c"][index], z["t"], z["delta"])):
        prev = z["t"][j - 1] if j else None
        row = prior.geometry(m, c, t, prev, z["m"][0], delta, L)
        row.update(hz=CFG[task]["hz"], motion_mm=math.dist(m, z["m"][max(0, j - 1)]) * 1000)
        rows.append(row)
        prior.temporal(rows, BASE)
    return rows


def schedule(length, native, hz):
    j = np.arange(length * hz // native)
    # exact integer time buckets: latest available original action at j/hz
    idx = j * native // hz
    return idx, np.r_[True, idx[1:] != idx[:-1]]


def response(task, d, hz, model, idx, new):
    """Physical-time ZOH. A held command is not another delta submission."""
    ad = A.adapter(task.title())
    dt = 1 / hz
    m = positions(task, d["tcp"][:1])[0]
    c = m.copy()
    origin = m.copy()
    speed = np.zeros(3)
    lag = []
    t = m.copy()
    history = []
    length = 0.0
    end = None
    for j, k in enumerate(idx):
        if new[j]:
            meas = RobotMeasurement(j + 1, m.tolist(), A.Q, (0.0,) * 7, (0.0,) * 7, None, None)
            cand = ad.preview(
                d["action"][k],
                measurement=meas,
                commanded_orientation=A.Q,
                allow_stationary=True,
                require_seed_in_bounds=task == "push",
                max_increment_m=task_target_speed_m_s(LIMIT) * dt if task == "push" else None,
            )
            previous = t
            t = np.array(cand.candidate_ee_target_base_m)
            length += norm(t - previous)
            ad.accept(cand)
        B = math.dist(m, c) + math.hypot(*(t - c))
        if end is None and (
            (new[j] and B > L)
            or (j and math.dist(m, history[-1][2]) > L)
            or (task == "reach" and math.dist(m, c) > L)
        ):
            end = j
        history.append((m, c, t, B, length))
        c = c + cap(t - c, 0.009 * dt)
        lag.append(c)
        if model == "ideal":
            m = c
        elif model == "first_order":
            m = m + (c - m) * (1 - math.exp(-dt / 1.2))
        elif model == "delay":
            m = lag[-round(0.5 * hz) - 1] if j >= round(0.5 * hz) else origin
        elif model == "speed":
            m = m + cap(c - m, 0.004 * dt)
        elif model == "accel":
            speed = speed + cap(cap((c - m) / dt, 0.008) - speed, 0.020 * dt)
            m = m + speed * dt
        else:
            raise ValueError(model)
    m, c, t, B, length = map(np.asarray, zip(*history))
    return (
        dict(
            m=m,
            c=c,
            t=t,
            budget=B,
            length=length,
            track=norm(m - c),
            target=norm(t - m),
            counterfactual=np.arange(len(idx)) > (end if end is not None else len(idx)),
        ),
        end,
    )
