#!/usr/bin/env python3
"""Where the PD classification fails, weighed on ground truth, from the tracker's own reason of every label (last column `why` of track_debug_csv, see whyStatus() in tracker_node.cpp). ForeLab moving.
MISSED: every instant of a still annotated person (<= 0.3 m/s, within 20 m, same GT as stops_score.py). Published = a D/PD track within 0.5 m. Otherwise the reason of the person's track (matched, within 0.5 m; the tallest), or 'no track'; whether the centre is in the image;
 and whether the evidence had existed before: within the last 10 s / ever, a track on the same person (0.5 m) had a movable class or the PD by motion, on the same id or on another one (= lost at a track change).
FALSE: every PD on nobody (> 1 m from every annotated person), by reason, by view, by whether the track was ever on a person.
usage (evaluation container): pd_limit.py <log csv> ..."""
import os, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd
F = M['frames']; gb = M['gb']; f = F / 1e9; stop = {(s['i'], t) for s in M['S'] for t in s['ns'] if t / 1e9 >= s['t0'] + 1}
def one(p):
    L = pd.read_csv(p, on_bad_lines='skip', low_memory=False, usecols='t id x y ox oy matched confirmed hits speed fov cls status sz sx sy cls_from cls_seen cls_lost lost_ago motion_ticks motion_pd why'.split()); L = L[L.matched == 1]
    k = np.clip(np.searchsorted(f, L.t), 1, len(f) - 1); k = np.where(abs(f[k] - L.t) < abs(f[k - 1] - L.t), k, k - 1); L = L[abs(f[k] - L.t.values) < .06].assign(k=k[abs(f[k] - L.t.values) < .06]); L['cl'] = ~L.cls.fillna('-').astype(str).isin(['-', '']); L['pub'] = L.status.isin(['dynamic', 'potentially_dynamic', 'coasting_pub']) & (L.confirmed == 1)
    by = dict(tuple(L.groupby('k'))); run = Path(p).parent.name; had = {}; R = []; N = []; ever = set()
    for j, t in enumerate(F):
        q = by.get(j)
        if q is None: continue
        g = gb[t]; xy = q[['ox', 'oy']].to_numpy(float); al = M['allp'][t]; da = np.hypot(*(al[:, None] - q[['x', 'y']].to_numpy(float)).transpose(2, 0, 1)).min(0); ids = q.id.to_numpy()
        for i in np.where((q.why.astype(str).str.startswith('PD') & q['pub']).to_numpy() & (da > 1))[0]: r = q.iloc[i]; N.append((run, r.why, int(r.fov), int(r.id) in ever, int(r.id), r.cls_seen))
        ever |= {int(x) for x in ids[da < .5]}
        D = np.hypot(*(g[['x', 'y']].to_numpy(float)[:, None] - xy).transpose(2, 0, 1))
        for u, (pid, st) in enumerate(zip(g.track_id, g.state)):
            near = D[u] < .5; n = q[near]; e = n[n.cl | (n.motion_pd == 1)]; h = had.get(pid)
            if st != 'dynamic':
                if n['pub'].any(): w, v, a = 'published', int(n.fov.max()), ''
                elif n.empty: w, v, a = 'no track within 0.5 m', -1, ''
                else:
                    r = n.sort_values('sz').iloc[-1]; w, v = r.why if r.confirmed else 'unconfirmed', int(r.fov)
                    a = 'never before' if h is None else ('last 10 s' if t / 1e9 - h[0] <= 10 else 'older') + (', same id' if int(r.id) in h[1] else ', other id')
                R.append((run, pid, t, (pid, t) in stop, w, v, a, '' if n.empty else int(n.motion_ticks.max()), '' if n.empty else round(float(n.sz.max()), 2)))
            if len(e): had[pid] = (t / 1e9, {int(x) for x in e.id} | (h[1] if h else set()))
    return pd.DataFrame(R, columns='run pid t stop why fov before ticks height'.split()), pd.DataFrame(N, columns='run why fov ever id seen'.split())
if __name__ == '__main__':
    with Pool(6) as P: Z = P.map(one, A, chunksize=1)
    R = pd.concat(z[0] for z in Z); N = pd.concat(z[1] for z in Z); pd.set_option('display.width', 220); R.to_pickle(os.path.expanduser('/home/duccio/sins_scratch/pd_limit_missed.pkl')); N.to_pickle('/home/duccio/sins_scratch/pd_limit_false.pkl')
    for n, q in (('all still instants', R), ('the 24 stops, from 1 s after', R[R.stop])):
        m = q[q.why != 'published']; print(f'\n== {n}: {len(q)}, without a D/PD track within 0.5 m {len(m)} ({100 * len(m) / len(q):.1f}%)'); x = m.assign(view=m.fov.map({0: 'out of view', 1: 'in view', -1: '-'})); print(x.groupby(['why', 'view']).size().unstack(fill_value=0).assign(share=lambda z: (100 * z.sum(axis=1) / len(m)).round(1)).sort_values('share', ascending=False).to_string())
        y = m[m.before != '']; print('had the person a movable class or PD by motion before?'); print(y.before.value_counts().to_string()); print('ticks of proven motion on those tracks', pd.cut(y.ticks.astype(int), [-1, 0, 5, 10, 19, 1e9], labels=['0', '1-5', '6-10', '11-19', '20+']).value_counts().sort_index().to_dict())
    print(f'\n== PD on nobody: {len(N)}'); print(N.assign(view=N.fov.map({0: 'out of view', 1: 'in view'}), e=np.where(N.ever, 'once on a person', 'never')).groupby(['why', 'e', 'view']).size().unstack(fill_value=0).to_string())
