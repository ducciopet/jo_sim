#!/usr/bin/env python3
"""Any A/B (old arm vs new arm): the false positives and the misses that only one arm has (same window, rep and grid time, within 1 m), summed by window and by place (3 m cells).
usage (evaluation container): arms_diff.py <window,...> <results dir with e4/> <old arm> <new arm>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); WS = sys.argv[1].split(','); E, OLD, NEW = sys.argv[2] + '/e4', sys.argv[3], sys.argv[4]; sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry
def one(q):
    w, k = q; S = {}
    for a in (OLD, NEW):
        c = argparse.Namespace(**json.load(open(f'{E}/{a}/e3/{a if k == 1 else f"{a}r{k}"}_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(c.run)[0]
        p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c); cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate); grid = make_grid(gt, cfg); dim = {(t, i): (l, ww) for t, i, l, ww in zip(p.t_ns, p.track_id, p.l, p.w)} if 'l' in p else {}
        for t, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
            P = gate(t, G, P); M = _match(G, P, c.match_dist)[0]; mg, mp = {m[0] for m in M}, {m[1] for m in M}
            near = lambda x, y: min([np.hypot(x - g[1], y - g[2]) for g in G], default=99.)
            S.setdefault(round(t, 3), {})[a] = ([(P[j][1], P[j][2], P[j][3], P[j][0], near(P[j][1], P[j][2])) for j in range(len(P)) if j not in mp], [(G[i][1], G[i][2], G[i][3], G[i][0], 0.) for i in range(len(G)) if i not in mg])
    R = []
    for t, d in S.items():
        for kind in (0, 1):
            for a, b in ((NEW, OLD), (OLD, NEW)):
                for r in d[a][kind]:
                    if not any(np.hypot(r[0] - u[0], r[1] - u[1]) < 1 for u in d[b][kind]): R.append(dict(w=w, k=k, t=t, kind='fp' if kind == 0 else 'fn', only=a, x=r[0], y=r[1], state=r[2], id=r[3], near=r[4]))
    return R
if __name__ == '__main__':
    pd.set_option('display.width', 200); pd.set_option('display.max_rows', 200)
    with Pool(12) as P: D = pd.DataFrame(sum(P.map(one, [(w, k) for w in WS for k in (1, 2, 3)], chunksize=1), []))
    D['near_agent'] = pd.cut(D.near, [-1, 1, 2, 4, 100], labels=['<1', '1-2', '2-4', '>4']); print(D.groupby(['w', 'kind', 'only']).size().unstack(fill_value=0))
    print(D[D.kind == 'fp'].groupby(['w', 'only', 'state', 'near_agent'], observed=True).size().unstack(fill_value=0))
    D['cell'] = (D.x // 3 * 3).astype(int).astype(str) + ',' + (D.y // 3 * 3).astype(int).astype(str)
    for (w, o), g in D[D.kind == 'fp'].groupby(['w', 'only']):
        z = g.groupby('cell').agg(n=('t', 'size'), reps=('k', 'nunique'), tracks=('id', 'nunique'), state=('state', lambda s: s.mode()[0]), near=('near', 'median')).sort_values('n', ascending=False).head(5); print(w, 'fp only in', o); print(z.to_string())
