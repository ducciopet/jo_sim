#!/usr/bin/env python3
"""How often a confirmed track that was not seen comes back on a box that another confirmed track held on the scan before (within 0.3 m), and who was right. ForeLab moving, tracker log.
Groups: the returning track has class person or none; the holder has class person or none, and was still (< 0.25 m/s) or not. On a person = annotated person within 0.5 m of the box; the same person = the one the track was on when last seen.
usage (evaluation container): taken_boxes.py <csv> ..."""
import os, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd
def one(p):
    L = pd.read_csv(p, on_bad_lines='skip', low_memory=False, usecols='t id ox oy confirmed matched speed cls status'.split()); f = M['frames'] / 1e9; ids = {t: g for t, g in M['gt'].groupby('t_ns')}
    def who(t, x, y):
        k = np.abs(f - t).argmin()
        if abs(f[k] - t) > .06: return None
        g = ids[M['frames'][k]]; d = np.hypot(g.x - x, g.y - y); return int(g.track_id.iloc[d.argmin()]) if d.min() < .5 else -1
    L = L[L.confirmed == 1]; S = L[L.matched == 1].sort_values(['id', 't'], kind='stable'); g = S.groupby('id'); S['pt'], S['px'], S['py'] = g.t.shift(), g.ox.shift(), g.oy.shift(); ts = np.sort(L.t.unique()); by = dict(tuple(S.groupby('t'))); out = []
    for r in S[(S.t - S.pt) > .15].itertuples():
        k = np.searchsorted(ts, r.t); q = by.get(ts[k - 1]) if k else None; d = np.hypot(q.ox - r.ox, q.oy - r.oy) if q is not None else None; h = q.loc[d.idxmin()] if q is not None and d.min() < .3 and q.id[d.idxmin()] != r.id else None
        # the holder must have lost it: not matched within 0.3 m now
        if h is not None: n = by[r.t]; n = n[n.id == h.id]; h = None if len(n) and np.hypot(n.ox.iloc[0] - h.ox, n.oy.iloc[0] - h.oy) < .3 else h
        now, was = who(r.t, r.ox, r.oy), who(r.pt, r.px, r.py); c = lambda v: 'person' if isinstance(v, str) and v not in ('-', '') else 'no class'
        out.append((c(r.cls), 'none there' if h is None else c(h.cls) + (' still' if h.speed < .25 else ' moving'), 'not annotated' if now is None else 'on nobody' if now < 0 else 'same person' if now == was else 'another/first person', r.t - r.pt))
    return pd.DataFrame(out, columns=['returning', 'holder', 'now', 'gap'])
if __name__ == '__main__':
    with Pool(1) as P: D = pd.concat(P.map(one, A, chunksize=1))
    for n, q in (('all absences', D), ('absent 0.5 s or more', D[D.gap >= .5])): print(n); print(q.groupby(['returning', 'holder', 'now']).size().unstack(fill_value=0).to_string())
