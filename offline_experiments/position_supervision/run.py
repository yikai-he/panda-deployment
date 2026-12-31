"""Run from the repository root with PYTHONPATH=src python3 -m offline_experiments.position_supervision.run."""
import argparse
import csv
import gzip
import hashlib
import json
import platform
from importlib.metadata import version
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import yaml
from statistics import fmean

from panda_deployment.franky_motion import Limits
from .baseline import ROOT
from .extras import floats, regions, log_inventory
from .metrics import replay, summarize, aggregate, detection, groups
from .scenarios import scenarios, episode

HERE = Path(__file__).parent


def save(path, items):
    with path.open('x',newline='') as f:
        writer = None
        for item in items:
            if writer is None:
                writer = csv.DictWriter(f, fieldnames=item)
                writer.writeheader()
            writer.writerow(item)


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def oracle(episodes):
    reference = json.loads((ROOT/'tests/controller_1d31638.json').read_text())
    for r in episodes:
        if r['axis'] != 'X' or r['exp'] not in (1,5):
            continue
        task = 'panda-reach-v3' if r['task']=='Reach' else 'panda-push-cube-v3'
        key = f"{task}/{r['bias']}/{r['scenario']}"
        if r['exp']==5 and r['scenario'] not in ('blocked','lag'):
            continue
        if key in reference:
            observed = [r[k] for k in ('accepted','rejected','submitted','first_rejection')]
            observed.append(r['termination'] if r['rejected'] else None)
            yield dict(key=key,expected=reference[key][:5],observed=observed,match=observed==reference[key][:5])


def run(cfg, selected, out):
    episodes, sensors, sweeps = [], [], []
    counts = Counter()
    limits = Limits.load_offline(out/'config.json')
    with gzip.open(out/'timestep_metrics.csv.gz','xt',compresslevel=3,newline='') as ticks, (
            gzip.open(out/'disagreement_cases.csv.gz','xt',compresslevel=3,newline='')) as flags:
        for i,(exp,task,name,options) in enumerate(scenarios(cfg,selected),1):
            rows = episode(cfg,limits,exp,task,name,**options)
            replay(rows,cfg)
            meta = dict(id=i,exp=exp,task=task,scenario=name)
            episodes.append(dict(**meta,**{k:rows[0][k] for k in ('mode','axis','bias','angle','hz','seed','magnitude')},
                                 **summarize(rows,len(rows) if exp in (2,3) else cfg['steps'])))
            for row in rows:
                row.update(meta)
                if i==1 and row['step']==1:
                    streams = [csv.DictWriter(f,fieldnames=row) for f in (ticks,flags)]
                    for w in streams:
                        w.writeheader()
                streams[0].writerow(row)
                if not row['counterfactual']:
                    for method in 'BCDEF':
                        counts[exp,task,method,row[method]] += 1
                    if any(row[k] in ('extra_alert','baseline_only','unknown') for k in 'BCDEF'):
                        streams[1].writerow(row)
                if exp == 6:
                    sensors.append(row)
                if exp in (2,3):
                    sweeps.append(row)
    if episodes:
        save(out/'episode_metrics.csv',episodes)
        overview = []
        for (exp,task),g in groups(episodes,'exp','task'):
            total = lambda k: sum(r[k] for r in g)
            attempts = total('attempts')
            overview.append(dict(exp=exp,task=task,n=len(g),attempts=attempts,accepted=total('accepted'),
                                 rejected=total('rejected'),submitted=total('submitted'),
                                 acceptance=total('accepted')/attempts if attempts else None,
                                 rejection=total('rejected')/attempts if attempts else None,
                                 finished=total('completion'),completion=total('completion')/len(g),
                                 premature=total('premature')/len(g),shared_only=total('shared_only'),
                                 multiple=total('multi'),clip_ratio=total('clip_count')/attempts if attempts else None,
                                 mean_episode_delta_difference_mm=fmean(x['mean_difference_mm'] for x in g)))
        save(out/'overview.csv',overview)
        save(out/'summary.csv',aggregate(episodes))
        save(out/'coverage.csv',(dict(exp=e,task=t,method=m,category=c,count=v)
                                 for (e,t,m,c),v in sorted(counts.items())))
        standard = json.loads((HERE/'config.json').read_text())
        matches = list(oracle(episodes)) if {**cfg,'seeds':standard['seeds']} == standard else []
        if matches:
            save(out/'oracle.csv',matches)
            if not all(r['match'] for r in matches):
                raise ValueError('Different conditions or oracle mismatch: inspect oracle.csv')
    if sweeps:
        save(out/'sweeps.csv',sweeps)
        angular = []
        for (task,bias),group in groups([r for r in sweeps if r['exp']==3],'task','bias'):
            forward,reverse = group[0],group[-1]
            angular.append(dict(task=task,bias=bias,accepted=sum(r['accepted'] for r in group),
                                n=len(group),min_angle=min((r['angle'] for r in group if r['accepted']),default=None),
                                reverse_minus_forward=int(reverse['accepted'])-int(forward['accepted']),
                                budget_gap_mm=forward['budget_mm']-reverse['budget_mm']))
        if angular:
            save(out/'angular.csv',angular)
        maxima = []
        for (task,bias,angle), group in groups([r for r in sweeps if r['exp']==2],'task','bias','angle'):
            a = [r['magnitude'] for r in group if r['accepted']]
            maxima.append(dict(task=task,bias=bias,angle=angle,max_accepted=max(a) if a else None,
                               sampled_ratio=len(a)/len(group),clipped=sum(r['rate_clip'] or r['box_clip'] for r in group)))
        if maxima:
            save(out/'maxima.csv',maxima)
    if sensors:
        save(out/'detection.csv',detection(sensors))
        save(out/'detection_prefix.csv',detection([r for r in sensors if not r['counterfactual']]))
    if 3 in selected:
        save(out/'region.csv',regions(cfg))
        with (out/'region.csv').open() as stream:
            area = []
            for (b,),g in groups(csv.DictReader(stream),'bias'):
                L = cfg['position_limits']['translation_budget_m']*1000
                ball = 4*np.pi*max(0,L-float(b))**3/3
                area.append(dict(bias=b,xy_samples=len(g),grid_ratio=fmean(x['inside']=='True' for x in g),
                                 volume_fraction_of_unbiased=ball/(4*np.pi*L**3/3),
                                 volume_fraction_of_reach_cube=ball/200**3))
            save(out/'area.csv',area)
    if 7 in selected:
        save(out/'inventory.csv',log_inventory())
    if 8 in selected:
        save(out/'float.csv',floats(cfg))
    return episodes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--experiment',type=int,choices=range(1,9))
    parser.add_argument('--seeds',type=int,nargs='+')
    parser.add_argument('--config',type=Path,default=HERE/'config.json')
    parser.add_argument('--no-plots',action='store_true')
    args = parser.parse_args()
    cfg = json.loads(args.config.read_text())
    if args.seeds:
        cfg['seeds'] = args.seeds
    selected = [args.experiment] if args.experiment else list(range(1,9))
    out = HERE/'results'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    out.mkdir(parents=True,exist_ok=False)
    print(out,flush=True)
    (out/'config.json').write_text(json.dumps(cfg,indent=2))
    files = list(HERE.glob('*.py')) + list((ROOT/'legacy/configs').glob('policy_*cube_ros_smoke.yaml'))
    meta = dict(matplotlib=version('matplotlib'),parent_commit='1d31638',selected=selected,python=platform.python_version(),numpy=np.__version__,yaml=yaml.__version__,
                baseline_sha256=digest(ROOT/'tests/controller_1d31638.json'),
                source={str(f.relative_to(ROOT)):digest(f) for f in files})
    (out/'metadata.json').write_text(json.dumps(meta,indent=2))
    rows = run(cfg,selected,out)
    (out/'report.md').write_text('# Synthetic position supervision study\n\n'+
        f'Experiments {selected}. {len(rows)} runs including single-point probes. '+
        f'{sum(r["attempts"] for r in rows)} attempted actions. '+
        'Only the baseline advances state. Completion means reaching the step cap. '+
        'See the Chinese study for interpretation. Experiment 7 inventories existing files only.\n')
    if not args.no_plots:
        from .plotting import plot
        plot(out)


if __name__ == '__main__':
    main()
