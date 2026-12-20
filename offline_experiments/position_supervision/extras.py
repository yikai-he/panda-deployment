"""Static geometric cuts, numerical sensitivity and historical inventory."""
import math
from itertools import product

import numpy as np

from .baseline import ROOT


def regions(cfg):
    limit = cfg['position_limits']['translation_budget_m']*1000
    grid = np.linspace(-limit,limit,cfg['grid_n'])
    for r in cfg['bias_mm']:
        for x,y in product(grid,repeat=2):
            budget = math.hypot(x+r,y)+r
            yield dict(bias=r,x_mm=x,y_mm=y,budget_mm=budget,inside=budget<=limit)


def floats(cfg):
    limit = cfg['position_limits']['translation_budget_m']
    for dtype, origin, (axis,v), side in product((np.float32,np.float64), (0.,.125,.25,.5,1.),
                                                cfg['directions'].items(), (-1,0,1)):
        direction = np.array(v)/math.hypot(*v)
        m = np.full(3, origin, dtype=dtype)
        c = (m-direction*(limit/2)).astype(dtype)
        if side:
            toward = np.where(direction*side>0, -np.inf, np.inf).astype(dtype)
            c = np.where(direction==0,c,np.nextafter(c,toward))
        delta = m-c
        dist = math.dist(m,c)
        hypot = math.hypot(*delta)
        budget = dist+hypot
        yield dict(dtype=dtype.__name__,origin=origin,axis=axis,side=side,
                   dist_m=dist,hypot_m=hypot,budget_m=budget,margin_m=limit-budget,
                   dist_only_pass=2*dist<=limit,pass_mixed=budget<=limit,
                   native_sum_pass=bool(dtype(2)*np.linalg.norm(delta)<=dtype(limit)))


def log_inventory():
    for path in ROOT.rglob('*'):
        if not path.is_file() or set(path.relative_to(ROOT).parts) & {'.git','experiments','offline_experiments','.pytest_cache'}:
            continue
        if path.suffix in ('.jsonl','.log','.bag','.csv','.json','.mcap','.db3'):
            yield dict(file=str(path.relative_to(ROOT)),size=path.stat().st_size)
