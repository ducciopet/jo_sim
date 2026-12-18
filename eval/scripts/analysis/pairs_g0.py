#!/usr/bin/env python3
"""Walking pairs on G0 (night 18-19/12, analysis only): every MOVING scored GT row missed (e3, merged, 1 m) whose nearest other
scored GT is within 1.2 m and matched at that tick, i.e. the neighbour has a track and the agent has none of its own.
Reported per rep: rows, by window, by both-moving, by pair distance, and the distinct (gid, neighbour) pairs lasting >= 2 s.
G0 vehmem2 reps 1 2 3 4 6. usage: pairs_g0.py OUTDIR"""
import os, sys
OUTD = sys.argv[1]; sys.argv = sys.argv[:1]
sys.path[:0] = ['eval', 'eval/scripts/analysis']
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
    out = []
    for tg, gts, ps in zip(grid, GG, P):
        m, _ = G._match(gts, ps, 1.0); mg = {i for i, _, _ in m}
        for i, (gid, x, y, st) in enumerate(gts):
            if i in mg or st != 'dynamic': continue
            best = None
            for j, (g2, x2, y2, s2) in enumerate(gts):
                if j == i: continue
                d = np.hypot(x2 - x, y2 - y)
                if best is None or d < best[0]: best = (d, j, g2, s2)
            if best and best[0] <= 1.2 and best[1] in mg:
                out.append(dict(w=w, k=k, t=round(tg - grid[0], 1), gid=gid, nb=best[2], d=round(best[0], 2), nb_moving=best[3] == 'dynamic',
                                cls=cls.get(gid, '?')))
    return out
if __name__ == '__main__':
    reps = (1, 2, 3, 4, 6)
    jobs = [('G0', w, k) for w in G.WS for k in reps if (D.N / 'G0' / f'{w}_r{k}').is_dir()]
    with ProcessPoolExecutor(4) as ex: res = list(ex.map(one, jobs))
    df = pd.DataFrame([x for r in res for x in r]); n = len(reps)
    df.to_csv(OUTD + '/pairs_g0.csv.gz', index=False)
    print('moving FN with a matched neighbour <= 1.2 m, per rep:', len(df) / n)
    print('by window:', (df.groupby('w').size() / n).round(1).to_dict())
    print('neighbour moving:', (df.groupby('nb_moving').size() / n).round(1).to_dict())
    print('distance bins:', (pd.cut(df.d, [0, 0.5, 0.8, 1.0, 1.2]).value_counts().sort_index() / n).round(1).to_dict())
    print('class:', (df.groupby('cls').size() / n).round(1).to_dict())
    pr = df.groupby(['w', 'k', 'gid', 'nb']).t.agg(['size', 'min', 'max'])
    lasting = pr[pr['size'] >= 20]
    print('pairs with >= 2 s of such rows: per rep', round(len(lasting) / n, 1), ' rows in them per rep', round(lasting['size'].sum() / n, 1))
    print(lasting.groupby(level=['w', 'gid', 'nb'])['size'].mean().sort_values(ascending=False).head(10).round(0).to_string())
