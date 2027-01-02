#!/usr/bin/env python3
"""What the PD on nobody rest on: a class (camera) or motion (track_motion_pd_min_dynamic_ticks: class-less track published dynamic for 20 ticks). ForeLab moving, tracker log.
Every PD row; where (on a person < 0.5 m, nobody > 1 m, between); evidence; was the track ever within 0.5 m of a person before. For class rows on nobody of tracks never on a person: where the class began, in the camera's view or not.
usage (evaluation container): pd_origin.py <csv> ..."""
import os, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd
def one(p):
    L = pd.read_csv(p, on_bad_lines='skip', low_memory=False, usecols='t id ox oy x y confirmed matched dyn_ticks cls status fov speed sz sx sy'.split()); L = L[L.matched == 1].sort_values(['id', 't'], kind='stable'); f = M['frames'] / 1e9
    k = np.clip(np.searchsorted(f, L.t), 1, len(f) - 1); k = np.where(abs(f[k] - L.t) < abs(f[k - 1] - L.t), k, k - 1); ok = abs(f[k] - L.t.values) < .06
    L['d'] = [np.hypot(*(M['allp'][M['frames'][j]] - (u, v)).T).min() if o else np.nan for j, o, u, v in zip(k, ok, L.x, L.y)]; L['c'] = ~L.cls.fillna('-').astype(str).isin(['-', '']); L['dyn'] = (L.status == 'dynamic').astype(int); g = L.groupby('id')
    L['ever'] = (L.d < .5).astype(int).groupby(L.id).cummax(); L['dynbefore'] = g.dyn.cumsum(); s = L.c & ~g.c.shift(fill_value=False); q = L[s].set_index(['id'])
    L['cfov'] = L.fov.where(s).groupby(L.id).ffill(); L['cd'] = L.d.where(s).groupby(L.id).ffill(); L['cdyn'] = L.dynbefore.where(s).groupby(L.id).ffill(); L['age'] = (L.t - L.t.where(s).groupby(L.id).ffill())
    N = L[(L.confirmed == 1) & L.status.astype(str).str.startswith('potentia') & L.d.notna()].copy(); N['run'] = Path(p).parent.name; return N
if __name__ == '__main__':
    with Pool(3) as P: D = pd.concat(P.map(one, A, chunksize=1))
    D['where'] = np.where(D.d < .5, 'on a person', np.where(D.d > 1, 'on nobody', '0.5-1 m')); D['evidence'] = np.where(D.c, 'class', 'motion'); D['before'] = np.where(D.ever > 0, 'track once on a person', 'never on a person'); pd.set_option('display.width', 200)
    print(D.groupby(['where', 'evidence', 'before']).size().unstack(fill_value=0).to_string()); q = D[(D['where'] == 'on nobody') & (D.ever == 0)]
    print('on nobody, never on a person: different tracks', q.groupby('evidence').apply(lambda x: x.groupby(['run', 'id']).ngroups, include_groups=False).to_dict()); c = q[q.c].copy()
    c['class began'] = np.where(c.cfov == 1, 'in view', 'out of view'); c['nearest person then'] = pd.cut(c.cd.fillna(-1), [-2, -.5, .5, 1, 2, 99], labels=['not annotated', '<0.5', '0.5-1 m', '1-2 m', '> 2 m']); c['now'] = np.where(c.fov == 1, 'now in view', 'now out of view'); c['dynamic before the class'] = np.where(c.cdyn > 0, 'published dynamic before the class', 'never dynamic before')
    for k in ('class began', 'nearest person then', 'dynamic before the class'): print(c.groupby([k, 'now'], observed=True).size().unstack(fill_value=0).to_string())
    print('seconds since the class began, quartiles', c.age.quantile([.25, .5, .75]).round(1).tolist(), '| height, longest side', c.sz.median(), np.maximum(c.sx, c.sy).median())
    w = c.groupby(['run', 'id']).size().sort_values(ascending=False); print('tracks', len(w), 'the 20 biggest make', round(w.head(20).sum() / len(c), 2), 'of the rows')
