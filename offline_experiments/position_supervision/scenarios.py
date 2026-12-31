"""Synthetic generators. Length in metres, time in seconds, action vectors in Base before rotation."""
import math
from itertools import product

import numpy as np

from offline_experiments.motion import push_increment_m
from .baseline import adapter, candidate, supervision, admission, advance

MODELS = ['ideal', 'fast', 'slow', 'delay', 'velocity', 'acceleration', 'slow_reverse']
PUSH = ['ideal', 'ratio', 'lag', 'blocked', 'late_block', 'recover', 'reverse', 'constant', 'feedback']
SENSORS = ['clean','gaussian','bias','outlier','burst','drift','oscillation','frozen','delayed','decay']


def scenarios(cfg, selected):
    tasks = ['Push', 'Reach']
    biases = cfg['bias_mm']
    if 1 in selected:
        for task, bias, axis, name in product(tasks, biases, cfg['directions'],
                                             ['forward','reverse','zero','correct','alternate']):
            yield 1, task, name, dict(axis=axis, bias=bias)
    if 2 in selected:
        for task, b, a, angle in product(tasks, biases, cfg['amplitudes'], [0,90,180]):
            yield 2, task, 'amplitude', dict(bias=b, amplitude=a, angle=angle)
    if 3 in selected:
        for task, b, angle in product(tasks, biases, range(0,181,cfg['direction_step_deg'])):
            yield 3, task, 'direction', dict(bias=b, angle=angle)
    if 4 in selected:
        for task, hz, model in product(tasks, cfg['rates'], MODELS):
            yield 4, task, model, dict(hz=hz)
    if 5 in selected:
        for name in PUSH:
            yield 5, 'Push', name, {}
    if 6 in selected:
        for task, seed, name in product(tasks, cfg['seeds'], SENSORS):
            yield 6, task, name, dict(seed=seed)


def cap(v, length):
    n = math.hypot(*v)
    return v if n <= length else v*(length/n)


def observation(i, name, rng, cfg, hz):
    # A prescribed, independently timestamped moving reference for sensor tests.
    offset = .002*i/hz
    start = 20
    k = i-start
    obs = offset + rng.normal(0, cfg['noise_sigma_mm']/1000) if name != 'clean' else offset
    injected = k >= 0 and name not in ('clean','gaussian')
    if injected:
        if name == 'bias':
            obs += .004
        elif name in ('outlier','burst'):
            injected = k < (1 if name == 'outlier' else 4)
            if injected:
                obs += .012
        elif name == 'drift':
            obs += .00015*k
        elif name == 'oscillation':
            obs += .003*math.sin(math.pi*k/4)
        elif name == 'frozen':
            obs = .002*(start-1)/hz
        elif name == 'delayed':
            obs -= .002*6/hz
        elif name == 'decay':
            obs += .006*math.exp(-k/15)
    return obs, offset, injected


def episode(cfg, limits, exp, task, name, *, axis='X', bias=0, amplitude=None, angle=0, hz=None, seed=0):
    hz = hz or cfg['hz']
    rng = np.random.default_rng(seed)
    ad = adapter(task)
    origin = np.array(cfg['origin_m'])
    u = np.asarray(cfg['directions'][axis], dtype=float)
    u /= math.hypot(*u)
    n = 1 if exp in (2,3) else cfg['steps']
    m = c = old = origin
    prev = last_move = None
    speed = np.zeros(3)
    history = []
    halted = False
    rows = []
    for i in range(n):
        truth = None
        a = cfg['raw'][task] if amplitude is None else amplitude
        if exp in (1,2,3):
            c = m-u*(bias/1000)
        if exp == 6:
            obs, ref, truth = observation(i, name, rng, cfg, hz)
            m, c = origin+u*obs, origin+u*ref
        if exp == 1:
            if name == 'reverse' or (name == 'alternate' and i%2):
                a = -a
            elif name == 'zero':
                a = 0
            elif name == 'correct':
                a = max(-1, -bias/(ad.control.xyz_scale_m*1000))
        if exp == 4 and name == 'slow_reverse' and i >= 2*hz:
            a = -a
        if exp == 5:
            a = -1 if name == 'reverse' and i%40 >= 20 else 1
            if name == 'feedback' and prev is not None:
                a = float(np.clip((.01-(prev-m)[0])/.005, -1, 1))
        if exp in (2,3):
            rad = math.radians(angle)
            u_action = np.array([math.cos(rad), math.sin(rad), 0.])
            u_action[abs(u_action)<1e-15] = 0
        else:
            u_action = u
        velocity = (m-old)*hz
        stop = supervision(task, m, c, origin, prev, velocity, limits)
        # Even on a supervision stop the proposed point is useful as a shadow observation only.
        cand = candidate(ad, m, a*u_action, limits, hz)
        t = np.asarray(cand.candidate_ee_target_base_m)
        requested = ad.base_from_world[:3,:3] @ np.asarray(cand.delta_policy_world_m)
        limited = cap(requested, push_increment_m(limits, round(1e9/hz))) if task == 'Push' else requested
        delta = t-(m if task == 'Reach' or prev is None else prev)
        reason, check = admission(task, m, c, t, origin if prev is None else None, limits)
        accepted = not halted and not stop and not reason
        moved = accepted and advance(task, cand, ad, c, last_move, i+1 == n)
        if exp == 6 and halted:
            # Beyond the stop the accepted target stays fixed. No hypothetical acceptance.
            assert not moved
        row = dict(step=i+1, seconds=i/hz, hz=hz, bias=bias, axis=axis, angle=angle, seed=seed,
                   mode='fixed' if exp in (2,3,6) else 'closed', counterfactual=halted,
                   injected=truth, attempted=not halted and not stop, accepted=accepted,
                   rejected=not halted and not stop and bool(reason), submitted=moved,
                   supervision=stop, receipt_reason=reason if not halted and not stop else '',
                   shadow_check=check, shadow_admit=not reason, motion_mm=math.hypot(*(m-old))*1000,
                   speed_mm_s=math.hypot(*velocity)*1000, magnitude=abs(a),
                   rate_clip=cand.target_rate_limited, box_clip=cand.training_target_clipped,
                   requested_mm=math.hypot(*requested)*1000, adapted_mm=math.hypot(*delta)*1000,
                   difference_mm=math.dist(requested, delta)*1000, raw_grip=0.)
        vectors = dict(M=m, C=c, T=t, prior=prev, error=m-c, requested=requested, limited=limited,
                       delta=delta, tcp=cand.actual_tcp_base_m, target_tcp=cand.candidate_target_base_m,
                       raw=cand.raw_action[:3])
        for key, vec in vectors.items():
            for j, coord in enumerate('xyz'):
                row[f'{key}_{coord}'] = float(vec[j]) if vec is not None else None
        rows.append(row)
        if not accepted:
            halted = True
            old = m
            if exp != 6:
                break
            continue
        if moved:
            last_move = t
        prev = t
        ad.accept(cand)
        old = m
        if exp == 1 and name in ('forward','reverse','alternate'):
            m = m+cap(t-m,.0002)
        elif exp == 4:
            c = c+cap(t-c,cfg['planner_mm_s']/1000/hz)
            history.append(c)
            if name == 'ideal':
                m = c
            elif name in ('fast','slow','slow_reverse'):
                tau = .15 if name == 'fast' else 1.2
                m = m+(c-m)*(1-math.exp(-1/(tau*hz)))
            elif name == 'delay':
                delay = round(.5*hz)
                m = history[-delay-1] if len(history)>delay else origin
            elif name == 'velocity':
                m = m+cap(c-m,.004/hz)
            else:
                desired = cap((c-m)*hz,.008)
                speed = speed+cap(desired-speed,cfg['accel_mm_s2']/1000/hz)
                m = m+speed/hz
        elif exp == 5:
            if name == 'ideal':
                m = t
            elif name == 'ratio':
                m = m+.22*(t-m)
            elif name == 'lag':
                m = m+cap(t-m,.00005)
            elif name == 'blocked' or (name == 'late_block' and i>=15) or (name == 'recover' and 8<=i<20):
                pass
            elif name in ('constant','feedback','reverse'):
                m = m+cap(t-m,.0002)
            else:
                m = m+cap(t-m,.0011)
            c = m
    return rows
