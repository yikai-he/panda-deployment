"""B–F: observers only. SI positions at input, millimetres in reports."""
import math
from statistics import fmean, pstdev

import numpy as np


def cosine(a, b):
    norm = math.hypot(*a) * math.hypot(*b)
    return max(-1., min(1., float(np.dot(a, b)) / norm)) if norm else None


def reach_interval(r, theta, limit):
    if r > limit:
        return None
    d = (limit-r)**2 - (r*math.sin(theta))**2
    if d < 0:
        return None
    center = -r*math.cos(theta)
    lo, hi = max(0., center-math.sqrt(d)), center+math.sqrt(d)
    return (lo, hi) if hi >= lo else None


def first_excess(step, response, limit):
    return math.floor((limit-response)/(step-response))+1 if step > response else None


def geometry(m, c, t, prev, origin, delta, limit):
    track = math.dist(m, c)
    plan = math.hypot(*(t-c))
    target = math.dist(m, t)
    budget = track + plan
    prior = math.dist(m, prev) if prev is not None else None
    metrics = dict(track=track, plan=plan, target=target, request=math.dist(t, prev) if prev is not None else None,
                   origin=math.dist(m, origin), auth=math.dist(t, origin) if prev is None else None)
    flags = {k+'_over': v > limit if v is not None else None for k, v in metrics.items()}
    # Origin is a monitor during arming, not a cumulative path limit in streaming.
    active = [k for k, v in flags.items() if v and k != 'origin_over']
    return dict(**{k+'_mm': v*1000 if v is not None else None for k, v in metrics.items()},
                **flags, angle_cos=cosine(m-c, delta), budget_mm=budget*1000,
                remaining_mm=(limit-budget)*1000, shared_over=budget > limit,
                independent_over='|'.join(active), shared_only=budget > limit and not active,
                active_error_mm=prior*1000 if prior is not None else None,
                closer=target < prior if prior is not None else None,
                change_vs_active_mm=(target-prior)*1000 if prior is not None else None)


def temporal(rows, cfg):
    """Causal classification with no access to scenario labels or baseline decisions."""
    row = rows[-1]
    prev = rows[-2] if len(rows) > 1 else None
    window = rows[-cfg['window']:]
    errors = [x['track_mm'] for x in window]
    hz = row['hz']
    e = errors[-1]
    streak = (prev['streak'] if prev else 0)+1 if e > cfg['alert_mm'] else 0
    slope = (e-errors[0])*hz/(len(errors)-1) if len(errors)>1 else None
    growth = e-prev['track_mm'] if prev else None
    diff = row['target_mm']-prev['target_mm'] if prev else None
    spike = growth is not None and abs(growth) > cfg['innovation_mm']
    trend = len(window) == cfg['window'] and slope > cfg['growth_mm_s']
    sustained = streak >= cfg['persistence']
    immobile = len(window) == cfg['window'] and all(x['motion_mm'] < 1e-6 for x in window[1:])
    leading = len(window) == cfg['window'] and row['target_mm']-window[0]['target_mm'] > 1
    if spike:
        label = 'abrupt_change'
    elif immobile and (leading or trend):
        label = 'no_response_unknown_cause'
    elif trend:
        label = 'growing_gap'
    elif leading:
        label = 'target_lead'
    elif sustained and pstdev(errors) < .1:
        label = 'stable_bias'
    elif slope is not None and slope < -cfg['growth_mm_s']:
        label = 'decreasing_gap'
    elif len(window) < cfg['window'] or sustained:
        label = 'unknown'
    elif row['motion_mm'] > 0 and e > .1:
        label = 'lag_compatible'
    else:
        label = 'normal_compatible'
    row.update(track_delta_mm=growth, target_delta_mm=diff,
               growth_mm_s=growth*hz if growth is not None else None,
               target_growth_mm_s=diff*hz if diff is not None else None,
               streak=streak, duration_s=streak/hz, window_mean_mm=fmean(errors),
               window_max_mm=max(errors), window_sd_mm=pstdev(errors),
               window_rms_mm=math.sqrt(fmean(x*x for x in errors)), slope_mm_s=slope,
               instant=e > cfg['alert_mm'], temporal=trend or sustained, diagnosis=label,
               combined=spike or trend or sustained or leading, physical_cause='Unknown')


def scores(pairs):
    tp, fp, tn, fn = [sum(a == i and b == j for a, b in pairs) for i, j in [(1,1),(0,1),(0,0),(1,0)]]
    return dict(tp=tp, fp=fp, tn=tn, fn=fn, precision=tp/(tp+fp) if tp+fp else None,
                recall=tp/(tp+fn) if tp+fn else None, f1=2*tp/(2*tp+fp+fn) if 2*tp+fp+fn else None)
