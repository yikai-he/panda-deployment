"""Replot stored CSVs using the noninteractive Agg backend."""
import csv
import gzip
import json
from statistics import fmean, stdev
from collections import Counter

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle

from .metrics import groups

COLORS = {'Push':'#087e83','Reach':'#52469d'}
RED = '#ba4031'
PALETTE = ['#17658b','#008376','#ba7133','#a83142','#564597']


def read(file):
    with (gzip.open(file,'rt') if file.suffix == '.gz' else file.open()) as f:
        yield from csv.DictReader(f)


def nums(rows,key):
    return [float(r[key]) for r in rows]


def plot(out):
    cfg = json.loads((out/'config.json').read_text())
    # Archived Phase 3A experiment manifests predate the per-role configuration.
    limit = (cfg['position_limits']['translation_budget_m'] if 'position_limits' in cfg else cfg['max_step_m'])*1000
    figdir = out/'figures'
    figdir.mkdir(exist_ok=False)
    plt.rcParams.update({'font.size':10,'axes.spines.right':False,'axes.spines.top':False,
                         'pdf.fonttype':42,'axes.titleweight':'bold','axes.labelcolor':'#25344a',
                         'axes.prop_cycle':matplotlib.cycler(color=PALETTE)})
    def finish(fig,name,title,source):
        fig.suptitle(title,fontsize=14,weight='bold',y=.975)
        for ax in fig.axes:
            ax.set_axisbelow(True)
            ax.grid(alpha=.18)
        fig.text(.055,.023,f'Synthetic Experiment   /   L = {limit:g} mm    •    {source}',fontsize=8,color='#42546a')
        fig.tight_layout(rect=(0,.06,1,.93))
        for ext in ('png','pdf'):
            fig.savefig(figdir/(name+'.'+ext),dpi=320)
        plt.close(fig)
    if not (out/'episode_metrics.csv').exists():
        return
    eps = list(read(out/'episode_metrics.csv'))
    def by(exp):
        return [r for r in eps if int(r['exp'])==exp]
    if by(1):
        for j,key,title,ylabel in [
                (1,'acceptance','Tracking bias vs action acceptance','Accepted / attempted (%)'),
                (2,'first_rejection','Tracking bias vs first rejection','First rejected action'),
                (3,'mean_remaining','Tracking bias vs remaining budget','Mean remaining budget (mm)')]:
            fig,axes = plt.subplots(1,2,figsize=(10,4.6),sharey=True)
            for ax,task in zip(axes,COLORS):
                subset = [r for r in by(1) if r['task']==task and r['axis']=='X']
                for i,((scenario,),group) in enumerate(groups(subset,'scenario')):
                    y = [float(r[key])*(100 if j==1 else 1) if r[key] else np.nan for r in group]
                    ax.plot(nums(group,'bias'),y,marker=['o','s','^','x','+'][i],ms=5,lw=1.4,
                            color=PALETTE[i],label=scenario,alpha=.87)
                ax.set(title=task+'   /   +X bias',xlabel='Tracking bias (mm)')
                if j==3:
                    ax.axhline(0,color=RED,ls='--',lw=1)

            if j==2:
                for ax in axes:
                    ax.set_yscale('log')
                    ax.set_ylim(.8,cfg['steps']*1.1)
            axes[0].set_ylabel(ylabel)
            axes[1].legend(fontsize=8,loc='best')
            note = 'No point = no rejection' if j==2 else 'One trace per condition'
            finish(fig,f'{j:02}_bias_{key}',title,'episode_metrics.csv   /   '+note)
    if by(3):
        data = [r for r in read(out/'sweeps.csv') if r['exp']=='3']
        fig,axes = plt.subplots(1,2,figsize=(10,4.8),sharey=True)
        for ax,task in zip(axes,COLORS):
            for b in (1,3,5,8,10):
                selected = [r for r in data if r['task']==task and float(r['bias'])==b]
                if selected:
                    ax.plot(nums(selected,'angle'),nums(selected,'budget_mm'),label=f'{b} mm',lw=2)
            ax.axhline(limit,color=RED,ls='--',label='Budget limit')
            ax.set(title=task,xlabel='Action angle (degrees)',xticks=[0,45,90,135,180])
        axes[0].set_ylabel('Combined budget (mm)')
        axes[1].legend(fontsize=8,ncol=2)
        finish(fig,'04_direction','Action direction vs combined translation budget','sweeps.csv')
        region = list(read(out/'region.csv'))
        fig,axes = plt.subplots(1,4,figsize=(12,4.3),sharey=True)
        for ax,b in zip(axes,[0,5,10,15]):
            accepted = [r for r in region if float(r['bias'])==b and r['inside']=='True']
            ax.scatter(nums(accepted,'x_mm'),nums(accepted,'y_mm'),s=3,c=COLORS['Reach'],alpha=.45)
            ax.add_patch(Circle((-b,0),max(0,limit-b),fill=False,ec=RED,lw=1.4))
            ax.scatter([0],[0],c='black',marker='+',s=55)
            ax.set(xlim=(-22,22),ylim=(-22,22),aspect='equal',title=f'Bias {b} mm',xlabel='Base Δx (mm)')
        axes[0].set_ylabel('Base Δy (mm)')
        finish(fig,'05_region','Reach acceptance in the zero-Z plane','region.csv   /   Red: analytic boundary   /   +: zero action')
        fig,ax = plt.subplots(figsize=(7,4.6))
        biases = cfg['bias_mm']
        ratios = [100*fmean(r['inside']=='True' for r in region if float(r['bias'])==b) for b in biases]
        ax.plot(biases,ratios,'o-',color=COLORS['Reach'],label='XY grid in ±L square')
        ax.plot(biases,[100*(max(0,1-b/limit))**3 for b in biases],'s--',color=PALETTE[1],
                label='3D volume relative to unbiased ball')
        ax.set(xlabel='Tracking bias (mm)',ylabel='Accepted fraction (%)',ylim=(-3,104))
        ax.legend()
        finish(fig,'06_ratio','Reach action space under the shared budget','region.csv   /   Geometric support, not policy probability')
    series = [r for r in read(out/'timestep_metrics.csv.gz') if r['exp'] in ('4','5')]
    if by(5):
        for j,fields,title in [(7,['M_x','C_x','T_x'],'Push position during slow progress'),
                               (8,['track_mm','target_mm'],'Push errors during slow progress')]:
            fig,ax = plt.subplots(figsize=(7.6,4.6))
            sub = [r for r in series if r['scenario']=='lag']
            for i,key in enumerate(fields):
                y = np.array(nums(sub,key))
                if j==7:
                    y = (y-cfg['origin_m'][0])*1000
                labels = ['Measured','Commanded (= measured)','Requested'] if j==7 else ['Tracking error','Target error']
                ax.plot(nums(sub,'seconds'),y,label=labels[i],ls=['-','--','-'][i],lw=3-i*.55)
            if j==8:
                ax.axhline(limit,ls=':',color=RED,label='Budget limit')
            else:
                ax.plot(nums(sub,'seconds'),(np.array(nums(sub,'M_x'))-cfg['origin_m'][0])*1000+limit,
                        ':',color=RED,label='M + L (C = M)')
            ax.scatter(float(sub[-1]['seconds']),y[-1],marker='x',s=60,c=RED,label='Rejected',zorder=4)
            ax.set(xlabel='Time (s)',ylabel='Base X relative to origin (mm)' if j==7 else 'Error (mm)')
            ax.legend(fontsize=8)
            finish(fig,f'{j:02}_push',title,'timestep_metrics.csv.gz   /   lag')
        fig,ax = plt.subplots(figsize=(7.6,4.5))
        for name in ('ideal','ratio','blocked','recover','late_block'):
            sub = [r for r in series if r['exp']=='5' and r['scenario']==name and float(r['seconds'])<=7]
            ax.plot(nums(sub,'seconds'),nums(sub,'target_mm'),label=name.replace('_',' '),lw=2)
        ax.axhline(limit,color=RED,ls='--',label='Budget limit (C = M)')
        ax.set(xlabel='Time (s)',ylabel='Target error (mm)')
        ax.legend(fontsize=8,ncol=2)
        finish(fig,'09_block','Push tracking vs persistent blocking','timestep_metrics.csv.gz   /   First 7 s or until rejection')
    if by(6):
        fig,axes = plt.subplots(1,2,figsize=(11,4.9),sharey=True)
        data = list(read(out/'detection.csv'))
        for ax,task in zip(axes,COLORS):
            sub = [r for r in data if r['task']==task and int(r['events'])]
            for j,method in enumerate(['instant','temporal','combined','shared_over']):
                rows = [r for r in sub if r['method']==method]
                ax.bar(np.arange(len(rows))+.19*(j-1.5),nums(rows,'hits')/np.array(nums(rows,'events')),
                       width=.18,label=method.replace('_',' '))
            ax.set_xticks(range(len(rows)),[r['scenario'] for r in rows],rotation=38,ha='right')
            ax.set(title=task,ylim=(0,1.35),yticks=[0,.25,.5,.75,1])
        axes[0].set_ylabel('Fraction of injected events detected')
        axes[1].legend(fontsize=8,ncol=2)
        finish(fig,'10_detection','Error supervision across injected scenarios','detection.csv   /   Full fixed traces including shadow tails')
        fig,axes = plt.subplots(1,2,figsize=(10,5),sharey=True)
        for ax,task in zip(axes,COLORS):
            summary = [(s,nums(g,'accepted')) for (s,),g in groups([r for r in by(6) if r['task']==task],'scenario')]
            ax.errorbar(range(len(summary)),[fmean(g) for _,g in summary],
                        yerr=[stdev(g) if len(g)>1 else 0 for _,g in summary],fmt='o',capsize=3,color=COLORS[task])
            ax.set_xticks(range(len(summary)),[s for s,_ in summary],rotation=40,ha='right')
            ax.set_title(task)
        axes[0].set_ylabel('Accepted actions (mean ± sample SD)')
        finish(fig,'13_seeds','Sensor scenarios across seeds','episode_metrics.csv   /   Baseline prefix only')
    if by(1):
        fig,ax = plt.subplots(figsize=(9,4.7))
        terms = sorted(set(r['termination'] for r in by(1)))
        for j,task in enumerate(COLORS):
            counts = Counter(r['termination'] for r in by(1) if r['task']==task)
            ax.bar(np.arange(len(terms))+.36*(j-.5),[counts[t] for t in terms],.35,color=COLORS[task],label=task)
        ax.set_xticks(range(len(terms)),['Shared budget' if t.startswith('initial') else t.replace('_',' ') for t in terms])
        ax.set_ylabel('Episode count')
        ax.legend()
        finish(fig,'11_endings','Termination reasons across bias scenarios','episode_metrics.csv   /   Experiment 1 only')
    if by(4):
        fig,axes = plt.subplots(2,2,figsize=(10,6.6),sharey=True)
        for i,task in enumerate(COLORS):
            for j,key in enumerate(('step','seconds')):
                ax = axes[i,j]
                for hz,ls in zip(cfg['rates'],['-','--']):
                    sub = [r for r in series if r['exp']=='4' and r['task']==task and
                           r['scenario']=='slow_reverse' and int(r['hz'])==hz and float(r['seconds']) <= 3]
                    ax.plot(nums(sub,key),nums(sub,'budget_mm'),color=COLORS[task],ls=ls,label=f'{hz} Hz',lw=2)
                    if sub and sub[-1]['rejected']=='True':
                        ax.scatter(float(sub[-1][key]),float(sub[-1]['budget_mm']),marker='x',s=55,c=RED,zorder=3)
                ax.axhline(limit,color=RED,ls=':')
                ax.set(xlabel='Action index' if j==0 else 'Time (s)',ylabel=task+' budget (mm)')
                ax.legend(fontsize=8)
        finish(fig,'12_rates','Control frequency and reversal at 2 s','timestep_metrics.csv.gz   /   First 3 s   /   Red: budget limit and rejection')
