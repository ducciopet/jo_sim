#!/usr/bin/env python3
"""Where the PD boxes on nobody (> 1 m from every annotated person) come from, ForeLab moving, tracker log (track_debug_csv). Each run of matched scans of a track between two absences is one 'stay'.
For every PD row on nobody: how that stay began (never absent / after an absence, with the jump of the box from where it was last seen), and whether the track was on a person (< 0.5 m) before that stay, in it, or never.
usage (evaluation container): pd_on_nobody.py <arm>=<csv,csv,...> ..."""
import os, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd
def one(z):
    a, p = z; L = pd.read_csv(p, on_bad_lines='skip', low_memory=False, usecols='t id ox oy x y confirmed matched speed cls status fov'.split()); L = L[L.matched == 1].sort_values(['id', 't'], kind='stable')
    f = M['frames'] / 1e9; k = np.clip(np.searchsorted(f, L.t), 1, len(f) - 1); k = np.where(abs(f[k] - L.t) < abs(f[k - 1] - L.t), k, k - 1); ok = abs(f[k] - L.t.values) < .06
    L['d'] = [np.hypot(*(M['allp'][M['frames'][j]] - (u, v)).T).min() if o else np.nan for j, o, u, v in zip(k, ok, L.x, L.y)]
    g = L.groupby('id'); L['gap'] = g.t.diff().fillna(0); L['jump'] = np.hypot(g.ox.diff(), g.oy.diff()).fillna(0); new = L.gap > .25; L['stay'] = new.groupby(L.id).cumsum(); q = L.groupby(['id', 'stay'])
    L['g0'] = q.gap.transform('first'); L['j0'] = q.jump.transform('first'); L['onp'] = (L.d < .5).astype(int); c = L.groupby('id').onp.cumsum(); s = q.onp.cumsum(); L['before'] = c - s > 0; L['inside'] = s > 0
    N = L[(L.confirmed == 1) & L.status.astype(str).str.startswith('potentia') & (L.d > 1)].copy(); N['arm'] = a; N['run'] = p
    N['how'] = np.where(N.stay == 0, 'never absent', np.where(N.j0 > .5, 'after absence, box jumped > 0.5 m', 'after absence, same place')); N['person'] = np.where(N.inside, 'on a person in this stay', np.where(N.before, 'on a person before the absence', 'never on a person'))
    return N[['arm', 'run', 'id', 'stay', 't', 'how', 'person', 'g0', 'j0', 'cls', 'fov', 'x', 'y']]
if __name__ == '__main__':
    with Pool(6) as P: D = pd.concat(P.map(one, [(a.split('=')[0], c) for a in A for c in a.split('=')[1].split(',')], chunksize=1))
    pd.set_option('display.width', 200); print(D.groupby(['how', 'person', 'arm']).size().unstack(fill_value=0).to_string()); print('sum', D.groupby('arm').size().to_dict(), '| class', D.groupby(['arm', 'cls']).size().unstack(fill_value=0).to_dict('index'))
    for a, q in D.groupby('arm'):
        w = q.groupby(['run', 'id', 'stay']).agg(n=('t', 'size'), t0=('t', 'min'), how=('how', 'first'), person=('person', 'first'), gap=('g0', 'first'), jump=('j0', 'first'), fov=('fov', 'mean'), x=('x', 'median'), y=('y', 'median')).sort_values('n', ascending=False).reset_index(); w['run'] = w.run.str.extract(r'/(\w+?)_forelab')[0]; w['t0'] -= M['frames'][0] / 1e9
        print(a, 'stays', len(w), 'biggest:'); print(w.head(12).round(2).to_string(index=False))
