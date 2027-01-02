#!/usr/bin/env python3
"""Why the class of a PD does not decay. ForeLab moving, tracker log (track_debug_lifecycle) + its csv. Each published PD row with a class, on nobody (> 1 m from every annotated person) and on a person (< 0.5 m):
where it stands for the camera (centre out of the images / in the 10% border band / well inside) and what this scan gave it: leaf or projection (YOLO box), anchor (memory of the spot), none (the decay counts).
For rows out of view: how the class stood when the track was last in view (last scan with evidence, seconds since).
usage (evaluation container): class_kept.py <replay dir>/<run> ..."""
import os, re, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd
E = re.compile(r"evidence #(\d+) t=([\d.]+) src=(\w+)"); Q = re.compile(r"decay #(\d+) cls='(\w*)' .* in_fov=(\d) reliable=(\d) det_cls='\w*' streak=(\d+)")
def one(p):
    p = Path(p); ev = []; last = None
    for l in open(p / 'off.log', errors='ignore'):
        if '[lifecycle]' not in l: continue
        m = E.search(l)
        if m: last = [int(m[1]), round(float(m[2]), 3), m[3], 0, 0, 0]; continue
        m = Q.search(l)
        if m and last and last[0] == int(m[1]): last[3:] = int(m[3]), int(m[4]), int(m[5]); ev.append(last); last = None
    V = pd.DataFrame(ev, columns='id tk src infov reliable streak'.split()); L = pd.read_csv(p / 'off.csv', on_bad_lines='skip', low_memory=False, usecols='t id x y confirmed matched cls status speed sz'.split()); L = L[L.matched == 1].copy(); L['tk'] = L.t.round(3)
    f = M['frames'] / 1e9; k = np.clip(np.searchsorted(f, L.t), 1, len(f) - 1); k = np.where(abs(f[k] - L.t) < abs(f[k - 1] - L.t), k, k - 1); ok = abs(f[k] - L.t.values) < .06
    L['d'] = [np.hypot(*(M['allp'][M['frames'][j]] - (u, v)).T).min() if o else np.nan for j, o, u, v in zip(k, ok, L.x, L.y)]
    L = L.merge(V, on=['id', 'tk'], how='left').sort_values(['id', 't'], kind='stable'); s = L.src.isin(['leaf', 'projection']); L['since'] = L.t - L.t.where(s).groupby(L.id).ffill(); L['d_ev'] = L.d.where(s).groupby(L.id).ffill(); L['src_ev'] = L.src.where(s).groupby(L.id).ffill()
    L['ever'] = (L.d < .5).astype(int).groupby(L.id).cummax(); c = ~L.cls.fillna('-').astype(str).isin(['-', '']); N = L[c & (L.confirmed == 1) & L.status.astype(str).str.startswith('potentia') & L.d.notna()].copy(); N['run'] = p.name; return N
if __name__ == '__main__':
    with Pool(6) as P: D = pd.concat(P.map(one, A, chunksize=1))
    pd.set_option('display.width', 200); D['where'] = np.where(D.d < .5, 'person', np.where(D.d > 1, 'nobody', 'between')); D['place'] = np.where(D.src.isna(), '?', np.where(D.infov == 0, '1 out of view', np.where(D.reliable == 1, '3 well inside', '2 border')))
    for w, q in D.groupby('where'): print('\n==', w, len(q), 'rows'); print(q.groupby(['place', 'src'], dropna=False).size().unstack(fill_value=0).assign(total=lambda x: x.sum(axis=1)).to_string())
    q = D[D['where'] == 'nobody']; print('\nnobody, by track once on a person or never'); print(q.groupby(['place', 'ever']).size().unstack(fill_value=0).to_string())
    o = q[q.place == '1 out of view']; print('\nnobody, out of view: seconds since the last YOLO box, quartiles', o.since.quantile([.1, .25, .5, .75, .9]).round(1).tolist(), '| nobody there at that instant too (> 1 m):', round((o.d_ev > 1).mean(), 2), '| last box by', o.src_ev.value_counts().to_dict())
    i = q[q.place != '1 out of view']; print('nobody, in view: src none, streak', i[i.src == 'none'].streak.value_counts().sort_index().to_dict()); print('speed of the rows, quartiles', q.speed.quantile([.25, .5, .75]).round(2).tolist()); D.to_pickle('/home/duccio/sins_scratch/class_kept.pkl')
