"""Offline-only Phase 3A checks. Nothing here opens a device or ROS endpoint."""
import ast
import json
import math

import numpy as np
import pytest

from offline_experiments.position_supervision import analysis, baseline, metrics, scenarios
from offline_experiments.position_supervision.run import HERE, oracle
from panda_deployment.franky_motion import Limits

CONFIG = HERE/'config.json'
CFG = json.loads(CONFIG.read_text())
LIMITS = Limits.load_offline(CONFIG)


def test_geometry():
    m, c, t = np.array([.003,.004,0]),np.zeros(3),np.array([.003,.004,.012])
    g = analysis.geometry(m,c,t,m,c,t-m,.02)
    assert [g[k+'_mm'] for k in ('track','plan','target','request','origin','budget','remaining')] == pytest.approx(
        [5,13,12,12,5,18,2])
    assert g['angle_cos'] == 0
    assert g['auth_mm'] is None
    assert not g['independent_over']


@pytest.mark.parametrize('a,b,value', [([0,0],[1,1],None),([1,1],[0,0],None),([2,0],[-1,0],-1),
                                        ([1,1],[2,2],1),([1,0],[0,1],0)])
def test_angle(a,b,value):
    actual = analysis.cosine(a,b)
    if value is None:
        assert actual is None
    else:
        assert actual == pytest.approx(value)


@pytest.mark.parametrize('r',[0,1,3,5,8,10,12,15,20,21])
def test_direction_geometry(r):
    for deg in range(0,181,5):
        a = math.radians(deg)
        interval = analysis.reach_interval(r,a,20)
        for size in (0,1,5,12,16,19,20,21):
            x = size*math.cos(a)
            y = size*math.sin(a)
            budget = math.hypot(r+x,y)+r
            if abs(budget-20)<1e-10:
                continue  # ULP-sensitive equality is tested separately below.
            assert (interval is not None and interval[0]<=size<=interval[1]) == (budget<=20)
            issue,_ = baseline.admission('Reach',(0.3,.3,.3),(.3-r/1000,.3,.3),
                                         (.3+x/1000,.3+y/1000,.3),None,LIMITS)
            assert bool(issue) == (budget>20)


def test_exact_edges_and_authorization():
    m = (.25,.125,.5)
    for x,over in [(.24,True),(math.nextafter(.24,.25),False),(math.nextafter(.24,0),True)]:
        assert bool(baseline.admission('Reach',m,(x,.125,.5),m,m,LIMITS)[0]) == over
    assert 2*abs(.25-.24) == .020000000000000018
    for task in ('Push','Reach'):
        assert baseline.admission(task,m,m,m,(.2,.125,.5),LIMITS)[0] == 'target_step_limit'
        assert baseline.admission(task,m,m,m,None,LIMITS) == ('','')
        assert baseline.admission(task,m,m,(-.1,.125,.5),None,LIMITS)[0] == 'target_outside_workspace'


def test_supervision_precedes_admission():
    m = (.25,.125,.5)
    c = (.22,.125,.5)
    assert baseline.supervision('Reach',m,c,m,m,(0,0,0),LIMITS) == 'tracking_error_limit'
    assert not baseline.supervision('Push',m,c,m,m,(0,0,0),LIMITS)
    assert baseline.supervision('Push',m,c,m,c,(0,0,0),LIMITS)
    assert 'speed' in baseline.supervision('Reach',m,c,m,m,(.011,0,0),LIMITS)


@pytest.mark.parametrize('name,speed,step',[('blocked',0,28),('lag',.05,30)])
def test_push_formula(name,speed,step):
    assert analysis.first_excess(10/math.sqrt(3)/8,speed,20)==step
    rows = scenarios.episode(CFG,LIMITS,5,'Push',name)
    metrics.replay(rows,CFG)
    assert len(rows)==step and rows[-1]['rejected']
    assert all(r['track_mm']==0 for r in rows)
    assert rows[-1]['target_growth_mm_s']==pytest.approx((10/math.sqrt(3)/8-speed)*8)
    assert rows[-1]['target_mm'] > 20 >= rows[-2]['target_mm']


def test_frozen_projection():
    collected = []
    for exp,task,name,kwargs in scenarios.scenarios(CFG,[1,5]):
        if kwargs.get('axis','X')!='X' or kwargs.get('bias',0) not in (0,1,3,5,10):
            continue
        rows = scenarios.episode(CFG,LIMITS,exp,task,name,**kwargs)
        metrics.replay(rows,CFG)
        collected.append(dict(exp=exp,task=task,scenario=name,axis='X',bias=kwargs.get('bias',0),
                              **metrics.summarize(rows,200)))
    matches = list(oracle(collected))
    assert len({r['key'] for r in matches})==len(matches)==44
    assert all(r['match'] for r in matches)


def test_sensor_replay_is_causal_and_deterministic():
    def trace(seed):
        rows = scenarios.episode(CFG,LIMITS,6,'Reach','outlier',seed=seed)
        metrics.replay(rows,CFG)
        return rows
    a = trace(17)
    assert trace(17)==a and trace(31)!=a
    assert not a[19]['injected'] and a[20]['injected']
    assert a[20]['instant'] and a[20]['combined'] and a[20]['temporal']
    assert a[20]['streak'] == 1 and a[20]['slope_mm_s'] > CFG['growth_mm_s']
    assert a[20]['window_mean_mm']==pytest.approx(np.mean([r['track_mm'] for r in a[16:21]]))
    assert all(r['counterfactual'] and not r['attempted'] and not r['submitted'] for r in a[21:])
    assert metrics.summarize(a,200)['accepted']==20


def test_label_statistics():
    s = analysis.scores([(1,1),(1,0),(0,1),(0,0),(0,0)])
    assert [s[k] for k in ('tp','fp','tn','fn')]==[1,1,2,1]
    assert s['precision']==s['recall']==s['f1']==.5
    assert analysis.scores([])['precision'] is None


def test_isolated_research_path():
    for path in HERE.glob('*.py'):
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.ImportFrom):
                assert (node.module or '').split('.')[0] not in {'scripts','franky','rospy','pyrealsense2'}
            if isinstance(node, ast.Import):
                assert not any(n.name.split('.')[0] in {'scripts','franky','rospy','pyrealsense2'} for n in node.names)
            if isinstance(node, ast.Call):
                assert getattr(node.func,'attr','') not in ('move','join_motion','poll_motion','Publisher','open_robot')
    for folder in ('src','scripts'):
        for path in (baseline.ROOT/folder).rglob('*.py'):
            assert 'offline_experiments' not in path.read_text()
