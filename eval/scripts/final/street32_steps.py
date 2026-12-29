#!/usr/bin/env python3
"""Does moving only the clusters of tracks already called moving make the objects jump? (29/12) Per moving agent of the reference and pair of consecutive scans: step of the joined cluster along the motion / step of the reference,
by what the track was called (published moving) at the two scans before: moving->moving, still->moving (the shift switches on), moving->still (it switches off).
usage (evaluation container): street32_steps.py"""
import contextlib, io, sys, numpy as np, pandas as pd
sys.argv = ['x', '--states']; src = open('eval/scripts/final/street32_why.py').read().replace("c = []\n", "c = []; FF = globals().setdefault('FF', {}); FF[p] = (F, KF, B, K)\n")
with contextlib.redirect_stdout(io.StringIO()): exec(src)
for p in P:
    F, KF, B, K = FF[p]; R = []
    for i, x in G.groupby('track_id'):
        tt = x.t_ns.values; ts = KF[(KF > tt[0]) & (KF < tt[-1])]; X, Y = np.interp(ts, tt, x.x.values), np.interp(ts, tt, x.y.values); pos = []; mv = []
        for t, a, b in zip(ts, X, Y):
            f = F[t]; d = np.hypot(f[:, 0] - a, f[:, 1] - b) if len(f) else np.array([9.]); j = d.argmin(); pos.append(f[j] if d[j] < .8 else (np.nan, np.nan))
            o = B.get(t); mv.append(bool(o is not None and ((np.hypot(o[0] - a, o[1] - b) < 1.) & (o[2] == 'dynamic')).any()))
        for k in range(2, len(ts)):
            if ts[k] - ts[k - 1] > 1.5e8 or np.isnan(pos[k][0]) or np.isnan(pos[k - 1][0]): continue
            v = np.array([X[k] - X[k - 1], Y[k] - Y[k - 1]]); n = np.hypot(*v)
            if n < .06: continue
            R.append((i, {(1, 1): 'moving -> moving', (0, 1): 'still -> moving', (1, 0): 'moving -> still', (0, 0): 'still -> still'}[mv[k - 2], mv[k - 1]], np.dot(np.array(pos[k]) - pos[k - 1], v) / n / n))
    R = pd.DataFrame(R, columns='id what ratio'.split()); print(p); print(R.groupby('what').ratio.agg(n='size', median='median', p25=lambda v: v.quantile(.25), p75=lambda v: v.quantile(.75), under_half=lambda v: 100 * (v < .5).mean()).round(2).to_string())
