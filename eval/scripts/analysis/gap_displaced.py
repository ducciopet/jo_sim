#!/usr/bin/env python3
"""Split the gap_vm2 "displaced 1-2.5 m" FN of G0 (vehmem2 reps 1 2 3 4 6): is the nearest published object in 1-2.5 m
unmatched (own box offset) or matched to another GT (neighbour box, the agent has no box)? usage: gap_displaced.py OUTDIR"""
import os, sys
sys.path[:0] = ['eval', 'eval/scripts/analysis']
os.environ.setdefault('GAPARMS', 'G0')
OUTD = sys.argv[1]; sys.argv = sys.argv[:1]
import gap_vm2 as G
import numpy as np, pandas as pd
from concurrent.futures import ProcessPoolExecutor
D, CE = G.D, G.CE
def one(job):
    a, w, k = job
    run = D.N / a / f'{w}_r{k}' / f'{D.tag(a, k)}_v2_{D.win(w)}'
    A = D.args_e3(w, run)
    odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, fr, odom, CE.odom_ground_z(A.odom), A)
    raw = pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    cfg = G.EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = G.make_grid(gt, cfg); GG = G.sample_gt(gt, grid, cfg); P = G.sample_pred(pred, grid, cfg)
    po = G.objects(pred)
    pbox = {(int(t), int(i)): (x, y, l, ww, yw) for t, i, x, y, l, ww, yw in zip(po['t_ns'], po['track_id'], po['x'], po['y'], po['l'], po['w'], po['yaw'])}
    pt = np.unique(po['t_ns'].to_numpy()) if len(po) else np.array([], int)
    out = []
    for tg, gts, ps in zip(grid, GG, P):
        m, _ = G._match(gts, ps, 1.0); mg = {i for i, _, _ in m}; mp = {j: i for i, j, _ in m}
        j0 = np.searchsorted(pt / 1e9, tg + 1e-6) - 1; ptk = int(pt[j0]) if j0 >= 0 else None
        for i, (gid, x, y, st) in enumerate(gts):
            if i in mg: continue
            dd = [np.hypot(p[1] - x, p[2] - y) for p in ps]
            sw = False
            for j, p in enumerate(ps):
                b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
                if (b and G.PM.contains(b, x, y)) or (dd[j] <= 1.0 and j in mp and mp[j] != i): sw = True; break
            if sw: continue
            near = [j for j, q in enumerate(dd) if 1.0 < q <= 2.5]
            if not near: continue
            free = [j for j in near if j not in mp]
            if free:
                j = min(free, key=lambda j: dd[j]); kind = 'own box offset (unmatched box nearby)'
            else:
                j = min(near, key=lambda j: dd[j]); kind = "neighbour's box (box matched to another GT)"
            out.append(dict(w=w, k=k, cls=G.ccls(cls.get(gid, '?')), moving=st == 'dynamic', kind=kind, d=round(dd[j], 2)))
    return out
if __name__ == '__main__':
    reps = (1, 2, 3, 4, 6)
    jobs = [('G0', w, k) for w in G.WS for k in reps if (D.N / 'G0' / f'{w}_r{k}').is_dir()]
    with ProcessPoolExecutor(4) as ex: res = list(ex.map(one, jobs))
    df = pd.DataFrame([x for r in res for x in r]); n = len(reps)
    df.to_csv(OUTD + '/disp.csv', index=False)
    print('jobs', len(jobs)); print((df.groupby('kind').size() / n).round(1).to_string())
    print((df.groupby(['w', 'kind']).size() / n).unstack().fillna(0).round(1).to_string())
    print((df.groupby(['cls', 'moving', 'kind']).size() / n).unstack().fillna(0).round(1).to_string())
    print(df[df.kind.str.startswith('own')].d.describe().round(2).to_string())
