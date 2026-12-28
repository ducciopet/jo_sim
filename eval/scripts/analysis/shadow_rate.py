#!/usr/bin/env python3
"""Can the shadow of the nearer mover explain the motion of a track held back as revealed background? (28/12, from the tracker's csv, nothing in SINS)
Rows held by the check although their straight travel is proven (large_travel) with motion evidence. A patch uncovered by a passer-by is seen from the sensor to move with the edge of the shadow: same sense, bearing
rate between 0 and the occluder's. ratio = bearing rate of the track / of the occluder, both over the last 0.5 s, for each occluder in the tracker's cone (cos 0.97, 0.3 m, its last 10 positions, moving);
released when no occluder has a ratio in [0, 1]. Truth from the annotation (inside a box + 0.5 m or within 1 m).
usage (evaluation container): shadow_rate.py <gt csv,...> <odom bag,...> <tracker csv,...> <name,...>"""
import os, sys
from pathlib import Path
import numpy as np, pandas as pd
from multiprocessing import Pool
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval')]
from harness.ros_io import load_odometry
def one(a):
    gt, od, cs, name = a; raw = pd.read_csv(gt, keep_default_na=False); raw = raw[(raw['class'] != '') & (raw.x != '')]; raw = raw.astype({q: float for q in 'x y l w yaw'.split()}); A = dict(list(raw.groupby('t_ns'))); fk = np.array(sorted(A)); o = load_odometry(od); ot, ox, oy = o[:, 0] / (1e9 if o[0, 0] > 1e12 else 1), o[:, 1], o[:, 2]
    L = pd.read_csv(cs, on_bad_lines='skip', low_memory=False); L = L[L.matched == 1]; H = {i: g[['t', 'x', 'y', 'dyn_ticks']].to_numpy(float) for i, g in L.groupby('id')}; by = {t: g for t, g in L.groupby('t')}; R = []
    q = L[(L.disocc == 1) & (L.large_travel == 1) & (L.motion_ev == 1)]
    for r in q.itertuples():
        s = np.array([np.interp(r.t, ot, ox), np.interp(r.t, ot, oy)]); s0 = np.array([np.interp(r.t - .5, ot, ox), np.interp(r.t - .5, ot, oy)])
        def rate(h):
            h = h[(h[:, 0] <= r.t + 1e-6) & (h[:, 0] >= r.t - .55)]
            if len(h) < 2: return np.nan
            p, z = h[-1], h[0]; sz = np.array([np.interp(z[0], ot, ox), np.interp(z[0], ot, oy)]); d = np.arctan2(p[2] - s[1], p[1] - s[0]) - np.arctan2(z[2] - sz[1], z[1] - sz[0]); return ((d + np.pi) % (2 * np.pi) - np.pi) / max(p[0] - z[0], 1e-3)
        c = np.array([r.x, r.y]) - s; rc = np.hypot(*c); w = rate(H[r.id]); rt = []
        for i, g in H.items():
            if i == r.id: continue
            g = g[(g[:, 0] <= r.t + 1e-6)]
            if not len(g) or g[-1, 0] < r.t - .75 or g[-1, 3] <= 0: continue
            P = g[-10:, 1:3] - s; n = np.hypot(P[:, 0], P[:, 1]); k = ((P @ c) / np.maximum(n * rc, 1e-6) >= .97) & (rc > n + .3)
            if k.any(): rt.append(w / (lambda x: x if abs(x) > 1e-3 else 1e-3)(rate(g)))
        V = A[fk[np.argmin(np.abs(fk - r.t * 1e9))]]; cs_, sn = np.cos(V.yaw), np.sin(V.yaw); dx, dy = r.x - V.x, r.y - V.y; m = (np.abs(cs_ * dx + sn * dy) <= V.l / 2 + .5) & (np.abs(-sn * dx + cs_ * dy) <= V.w / 2 + .5) | (np.hypot(dx, dy) <= 1); rt = np.array(rt, float)
        R.append(dict(w=name, id=r.id, on='agent' if m.any() else 'nothing', cls=V['class'][m].iloc[0] if m.any() else '', n_occ=len(rt), free=len(rt) > 0 and not ((rt >= 0) & (rt <= 1) | np.isnan(rt)).any(), L=max(r.sx, r.sy), v=r.speed, rng=rc))
    return R
if __name__ == '__main__':
    a = list(zip(*[x.split(',') for x in sys.argv[1:5]]))
    with Pool(min(9, len(a))) as P: R = pd.DataFrame(sum(P.map(one, a, chunksize=1), []))
    R = R[R.rng <= 20]; print(len(R), 'rows; no occluder found', (R.n_occ == 0).sum())
    for nm, q in (('all', R), ('footprint >= 1.3 m', R[R.L >= 1.3])): print(nm); print(q.groupby('on').agg(rows=('free', 'size'), tracks=('id', 'nunique'), released=('free', 'mean'), v=('v', 'median'), L=('L', 'median')).round(2).to_string()); print(q[q.free].groupby('on').agg(rows=('free', 'size'), tracks=('id', 'nunique')).to_string())
    print(R[R.free & (R.on == 'nothing')].groupby('w').size().to_dict(), R[R.on == 'agent'].groupby('cls').free.agg(['size', 'mean']).round(2).to_dict('index'))
