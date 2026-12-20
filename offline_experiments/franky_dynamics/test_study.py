"""Run with RUCKIG_PROBE pointing to the independent C++ executable."""
import os
from pathlib import Path
import numpy as np
import pytest
from offline_experiments.franky_dynamics.study import (
    AXIS, L, PROFILES, base, event_fields, mm, plan, shadow,
)


def test_axis_budget():
    np.testing.assert_allclose(PROFILES["custom"]*np.sqrt(3),[.010,.025,.25])
    np.testing.assert_allclose(AXIS,[.68,1.6,416])
    assert .010/np.sqrt(3)/20*200*1000 == pytest.approx(57.7350269)


def test_coordinate_frame_and_units():
    np.testing.assert_allclose(base(np.array([.01,.60,.2])),[.44,-.01,.299])
    assert mm(np.array([.003,.004,0])) == pytest.approx(5.)


def test_relative_timing_and_censoring():
    assert event_fields("x",0,"budget")["x_s"]==0
    assert event_fields("x",3,"budget")["x_s"]==pytest.approx(.15)
    assert event_fields("x",200,"none")["x_step"] is None


def test_preplanning_stop():
    m=np.array([[.4,.2,.3]])
    t=m+np.array([[.1,0.,0.]])
    assert L==.02
    assert shadow("reach",m,t,m[None],True)["end"][0]==0


@pytest.fixture
def exe():
    if "RUCKIG_PROBE" not in os.environ:
        pytest.skip("standalone Ruckig binary required")
    return Path(os.environ["RUCKIG_PROBE"])


def test_jerk_limited_axis(exe):
    path=plan(exe,np.zeros((1,3)),np.array([[[.1,0,0]]]),AXIS,125,1)[0,0]
    assert path[0,1]==pytest.approx(416*.001**3/6)
    assert path[-1,1]==pytest.approx(.0121193294)
    assert np.all(path[:,0]>.125)
    assert np.max(abs(np.diff(path[:,7],prepend=0)))<=.416000001
    np.testing.assert_allclose(path[:,2:4],0,atol=1e-12)


def test_replan_carries_state_and_resets_scenes(exe):
    start=np.zeros((2,3))
    targets=np.full((2,2,3),.1)
    path=plan(exe,start,targets,AXIS,50,50)
    continuous=plan(exe,start,targets[:,:1],AXIS,100,100)
    np.testing.assert_allclose(path[:,1,0,1:],continuous[:,0,0,1:],atol=1e-10)
    np.testing.assert_array_equal(path[0],path[1])
