"""Fixed-trace shadow replay and aggregation. No control functions here."""
import math
from collections import defaultdict, Counter
from statistics import fmean, stdev

import numpy as np

from .analysis import geometry, temporal, scores


def groups(rows, *keys):
    result = defaultdict(list)
    for r in rows:
        result[tuple(r[k] for k in keys)].append(r)
    return result.items()


def vector(row, key):
    return np.array([row[key+'_'+coord] for coord in 'xyz'])


def replay(rows, cfg):
    observed = []
    for row in rows:
        m, c, t, delta = [vector(row, k) for k in ('M','C','T','delta')]
        prior = vector(row,'prior') if row['prior_x'] is not None else None
        row.update(geometry(m,c,t,prior,np.array(cfg['origin_m']),delta,cfg['position_limits']['translation_budget_m']))
        observed.append(row)
        temporal(observed,cfg)
        # Disagreement with each observer, never an alternate execution decision.
        for key, alert in dict(B=bool(row['independent_over']), C=row['shared_over'],
                               D=row['temporal'], E=row['target_over'] or bool(row['request_over']),
                               F=row['combined']).items():
            if row['counterfactual'] or row['supervision']:
                group = 'unknown'
            elif row['accepted']:
                group = 'extra_alert' if alert else 'both_clear'
            else:
                group = 'both_flag' if alert else 'baseline_only'
            row[key] = group


def summarize(rows, n):
    live = [r for r in rows if not r['counterfactual']]
    last = live[-1]
    count = lambda k: sum(r[k] for r in live)
    values = lambda k: [r[k] for r in live if r[k] is not None]
    attempts = count('attempted')
    complete = count('accepted') == n
    reason = last['supervision'] or last['receipt_reason'] or 'step_limit'
    return dict(attempts=attempts, accepted=count('accepted'), rejected=count('rejected'),
                submitted=count('submitted'), completion=complete, premature=not complete,
                termination=reason, first_rejection=last['step'] if last['rejected'] else None,
                end_s=last['seconds'], motion_complete=None, task_success=None,
                alert_step=next((r['step'] for r in live if r['combined']),None),
                mean_track=fmean(values('track_mm')), max_track=max(values('track_mm')),
                rms_track=math.sqrt(fmean(x*x for x in values('track_mm'))),
                mean_target=fmean(values('target_mm')), max_target=max(values('target_mm')),
                mean_growth=fmean(values('growth_mm_s')) if len(live)>1 else None,
                mean_target_growth=fmean(values('target_growth_mm_s')) if len(live)>1 else None,
                mean_remaining=fmean(values('remaining_mm')), min_remaining=min(values('remaining_mm')),
                drift_mm=last['active_error_mm'], origin_mm=last['origin_mm'],
                shared_only=sum(r['shared_only'] and r['rejected'] for r in live),
                multi=sum('|' in r['independent_over'] for r in live),
                clip_count=sum(r['attempted'] and (r['rate_clip'] or r['box_clip']) for r in live),
                mean_difference_mm=fmean(values('difference_mm')),
                acceptance=count('accepted')/attempts if attempts else None,
                rejection=count('rejected')/attempts if attempts else None)


def aggregate(episodes):
    for (exp,task,name,hz), group in groups(episodes,'exp','task','scenario','hz'):
        attempts = sum(r['attempts'] for r in group)
        summary = dict(exp=exp,task=task,scenario=name,hz=hz,n=len(group),attempts=attempts,
                       acceptance=sum(r['accepted'] for r in group)/attempts if attempts else None,
                       rejection=sum(r['rejected'] for r in group)/attempts if attempts else None,
                       clip_ratio=sum(r['clip_count'] for r in group)/attempts if attempts else None,
                       outcomes=dict(Counter(r['termination'] for r in group)))
        for key in ('accepted','submitted','completion','premature','mean_track','max_track','rms_track',
                    'mean_target','max_target','mean_remaining','min_remaining','mean_difference_mm'):
            vals = [float(r[key]) for r in group]
            summary[key] = fmean(vals)
            summary[key+'_sd'] = stdev(vals) if len(vals)>1 else None
        yield summary


def detection(rows):
    for (task, name), group in groups(rows,'task','scenario'):
        for method in ('instant','temporal','combined','shared_over','baseline'):
            # Baseline is only scored up to its stop; shadow statistics use the full prescribed trace.
            subset = [r for r in group if method != 'baseline' or not r['counterfactual']]
            def predicted(r):
                return not r['accepted'] if method == 'baseline' else r[method]
            pairs = [(r['injected'],predicted(r)) for r in subset]
            delays = []
            events = 0
            for _, run in groups(subset,'seed'):
                event = [x for x in run if x['injected']]
                if event:
                    events += 1
                    first = next((x for x in event if predicted(x)),None)
                    if first:
                        delays.append(first['seconds']-event[0]['seconds'])
            yield dict(task=task,scenario=name,method=method,**scores(pairs),events=events,
                       hits=len(delays),mean_delay_s=fmean(delays) if delays else None,
                       sd_delay_s=stdev(delays) if len(delays)>1 else None)
