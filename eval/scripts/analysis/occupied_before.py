#!/usr/bin/env python3
"""Does "this place was already occupied" tell the false DYNAMIC boxes from the true ones (23/12)? On recorded runs and the windows' own scans, no learned model: for every published
dynamic box, the share of its points that had a point of the scan 1 s earlier (0.5 s too) within max(0.15 m, 2% of the range). A moving agent is where nothing was; a wall fragment
that slides along the wall is where the wall already was. true = within 0.5 m of an annotated agent, false = > 1 m from all, within 20 m.
usage (evaluation container): occupied_before.py <arm dir> <out csv>"""
import argparse, glob, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); D, OUT = sys.argv[1:3]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis'), str(J / 'eval/diagnostics/free_space')]
import numpy as np, pandas as pd
import coda_eval as C
from scipy.spatial import cKDTree
from multiprocessing import Pool
from first_vote import Ann, W
from free_space_probe import read_odom, scans
from harness.ros_io import load_obstacles, load_odometry, load_track_classes
def one(w):
    c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); od = load_odometry(c.odom); z = C.odom_ground_z(c.odom); an = Ann(c); a = os.path.basename(D.rstrip('/')); B = []
    for k in (1, 2, 3):
        run = f"{D}/{w}_r{k}/{a if k == 1 else f'{a}r{k}'}_v2_coda{w if '_' in w else '0_' + w}"; p = C.objects(load_obstacles(run)[0]); cl = load_track_classes(run); p = p[p.state == 'dynamic']; rd = C.robot_dist(p, od); p = p[(rd <= 20) & (rd >= 1.2) & (p.z - np.interp(p.t_ns / 1e9, z[:, 0], z[:, 1]) <= 2.5)]; B.append(p.assign(k=k, cls=[cl.get((int(t), int(i)), '') for t, i in zip(p.t_ns, p.track_id)]))
    B = pd.concat(B); B['rng'] = C.robot_dist(B, od); by = {t: g for t, g in B.groupby('t_ns')}; T_bv = np.array(json.load(open(c.gt[:-4] + '.json'))['T_base_velodyne']); T, M = read_odom(c.odom); H = []; R = []
    for t, q in scans(c.gt[:-7]):
        i = int(np.argmin(np.abs(T - t))); q = q[np.isfinite(q).all(1)]; q = q[np.hypot(q[:, 0], q[:, 1]) < 26]; X = M[i] @ T_bv; P = (q @ X[:3, :3].T + X[:3, 3]).astype(np.float32); H.append((t, P, None)); H = H[-12:]
        kk = [x for x in by if abs(x - t) < 2e6]
        if not kk: continue
        old = {}
        for lag in (.5, 1.):
            j = int(np.argmin([abs((t - h[0]) / 1e9 - lag) for h in H])); old[lag] = j if abs((t - H[j][0]) / 1e9 - lag) < .06 else None
        for r in by[kk[0]].itertuples():
            m = an.near(kk[0], r.x, r.y)
            if m is None: continue
            u = P[(np.abs(P[:, 0] - r.x) < 8) & (np.abs(P[:, 1] - r.y) < 8)]; cs, sn = np.cos(r.yaw), np.sin(r.yaw); dx, dy = u[:, 0] - r.x, u[:, 1] - r.y; u = u[(np.abs(cs * dx + sn * dy) <= r.l / 2 + .05) & (np.abs(-sn * dx + cs * dy) <= r.w / 2 + .05) & (np.abs(u[:, 2] - r.z) <= r.h / 2)]; o = dict(w=w, k=r.k, t=t, id=int(r.track_id), cls=r.cls, rng=r.rng, v=np.hypot(r.vx, r.vy), size=max(r.l, r.w), h=r.h, d=m[0], near=m[1], fov=m[3], n=len(u))
            for lag, j in old.items():
                if j is None or len(u) < 5: o[f'occ{lag}'] = np.nan; continue
                if H[j][2] is None: H[j] = (H[j][0], H[j][1], cKDTree(H[j][1]))
                o[f'occ{lag}'] = float(np.isfinite(H[j][2].query(u[:: max(1, len(u) // 200)], distance_upper_bound=max(.15, .02 * r.rng))[0]).mean())
            R.append(o)
    return pd.DataFrame(R)
def auc(a, b): s = np.concatenate([a, b]); r = pd.Series(s).rank().to_numpy(); return (r[len(a):].sum() - len(b) * (len(b) + 1) / 2) / max(1, len(a) * len(b))
if __name__ == '__main__':
    pd.set_option('display.width', 220)
    with Pool(7) as P: A = pd.concat(P.map(one, W, chunksize=1))
    A = A[(A.d <= .5) | (A.d > 1)]; A['truth'] = np.where(A.d <= .5, 'true', 'false'); A.to_csv(OUT, index=False, float_format='%.3f'); print(A.groupby('truth').agg(rows=('n', 'size'), no_answer=('occ1.0', lambda s: s.isna().mean()), few_pts=('n', lambda s: (s < 5).mean()), pts=('n', 'median')).round(2).to_string())
    for lag in ('occ0.5', 'occ1.0'):
        print(f'\n{lag}'); V = A[A[lag].notna()]
        for n, g in [('all', V), ('unclassified', V[V.cls == '']), ('classified', V[V.cls != ''])] + [(f'unclassified, points {b}', V[(V.cls == '') & V.n.between(*b)]) for b in ((5, 30), (31, 100), (101, 1e9))] + [('unclassified, v*lag > size', V[(V.cls == '') & (V.v * float(lag[3:]) > V['size'])])]:
            f, t = g[g.truth == 'false'][lag], g[g.truth == 'true'][lag]; print(f'  {n:32s} false {len(f):5d} median {f.median():.2f}  true {len(t):6d} median {t.median():.2f}  AUC {auc(t.to_numpy(), f.to_numpy()):.2f}  >=0.5: false {(f >= .5).sum()} true {(t >= .5).sum()}  >=0.8: false {(f >= .8).sum()} true {(t >= .8).sum()}')
    V = A[(A.cls == '') & (A['occ1.0'] >= .8)]; print('\nunclassified, occ1.0 >= 0.8 by window'); print(V.pivot_table(index='w', columns='truth', values='n', aggfunc='size', fill_value=0).to_string())
