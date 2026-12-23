#!/usr/bin/env python3
"""False positives of the e4 score on the recorded A/B runs, grouped by place in the scene, to see which objects cause them and why only in some runs (23/12).
usage (evaluation container): fp_sites.py <runs dir with V10/ V11/> <out rows csv.gz>"""
import argparse, glob, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); D, OUT = sys.argv[1:3]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from first_vote import Ann, W
from harness.metrics import EvalConfig, evaluate, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry, load_track_classes
def one(q):
    a, w, k = q; c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); an = Ann(c)
    run = f"{D}/{a}/{w}_r{k}/{a if k == 1 else f'{a}r{k}'}_v2_coda{w if '_' in w else '0_' + w}"; p = load_obstacles(run)[0]; cl = load_track_classes(run); q_, g, _ = C.joint_ignore(p, ign, fr, od, z, c)
    cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g); M = evaluate(gt, q_, cfg); grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(q_, grid, cfg); ft = np.unique(q_.t_ns); L = {(int(r.t_ns), int(r.track_id)): r for r in C.objects(p).itertuples()}; R = []
    for t, gs, ps in zip(grid, G, P):
        ps = g(t, gs, ps); m, _ = _match(gs, ps, cfg.match_dist); used = {j for _, j, _ in m}; i = np.searchsorted(ft / 1e9, t, side='right') - 1
        for j, x in enumerate(ps):
            if j in used: continue
            s = int(ft[i]); r = L[(s, int(x[0]))]; n = an.near(s, r.x, r.y) or (np.nan, '', None, False)
            R.append(dict(arm=a, w=w, k=k, t=t, id=int(x[0]), x=r.x, y=r.y, z=r.z, l=r.l, wd=r.w, h=r.h, v=np.hypot(r.vx, r.vy), state=r.state, cls=cl.get((s, int(x[0])), ''), d=n[0], near=n[1], obj=n[2]))
    assert len(R) == M.fp, (q, len(R), M.fp); return R
if __name__ == '__main__':
    pd.set_option('display.width', 230); pd.set_option('display.max_rows', 400)
    with Pool(12) as P: A = pd.DataFrame(sum(P.map(one, [(a, w, k) for w in W for a in ('V10', 'V11') for k in (1, 2, 3)], chunksize=1), []))
    A['kind'] = np.where(A.d <= 1, 'extra box on an agent', 'on nothing'); A['run'] = A.arm + '_' + A.k.astype(str); A['site'] = -1
    for w, g in A.groupby('w'):   # places: single linkage at 0.8 m on a 0.4 m grid, over all runs of the window
        c = {}; [c.setdefault((int(np.floor(x / .4)), int(np.floor(y / .4))), []).append(i) for i, x, y in zip(g.index, g.x, g.y)]; c = {q: v for q, v in c.items()}; seen = {}; n = 0
        for q in c:
            if q in seen: continue
            st = [q]; seen[q] = n
            while st:
                a, b = st.pop()
                for u in ((a + i, b + j) for i in (-1, 0, 1) for j in (-1, 0, 1)):
                    if u in c and u not in seen: seen[u] = n; st.append(u)
            n += 1
        for q, v in c.items(): A.loc[v, 'site'] = seen[q]
    A.to_csv(OUT, index=False, float_format='%.3f'); print('rows', len(A)); print(A.groupby(['kind', 'state']).size().unstack().to_string()); print(A.pivot_table(index=['w', 'kind', 'state'], columns='run', values='t', aggfunc='size', fill_value=0).to_string())
    S = A.groupby(['w', 'site']); T = S.agg(x=('x', 'median'), y=('y', 'median'), h=('h', 'median'), l=('l', 'median'), v=('v', 'median'), D=('state', lambda s: (s == 'dynamic').mean()), cls=('cls', lambda s: s.value_counts().index[0]), nothing=('kind', lambda s: (s == 'on nothing').mean()), near=('near', lambda s: s.value_counts().index[0]), t0=('t', 'min'), t1=('t', 'max')).round(2); r = A.pivot_table(index=['w', 'site'], columns='run', values='t', aggfunc='size', fill_value=0); T = T.join(r); T['tot'] = r.sum(axis=1); T['sd'] = r.std(axis=1).round(1)
    T[['t0', 't1']] = T[['t0', 't1']].sub(A.groupby('w').t.min(), axis=0, level='w').round(1); print('\nPLACES by spread between runs'); print(T.sort_values('sd', ascending=False).head(30).to_string())
    print('\nrows in places present in all 6 runs', int(T.tot[(r > 0).all(axis=1)].sum()), 'in 1-3 runs', int(T.tot[(r > 0).sum(axis=1) <= 3].sum()))
