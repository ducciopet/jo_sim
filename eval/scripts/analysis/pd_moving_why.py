#!/usr/bin/env python3
"""Why a MOVING agent is published as potentially dynamic. From the tracker's own csv (track_debug_csv) of the replays in <dir>/<window>/A: rows published PD, nearest track of a GT agent (1 m, one to one per scan) that moves
at >= 0.5 m/s; the first test that kept the track from being dynamic, read in the order of the code. usage (evaluation container): pd_moving_why.py <dir>"""
import os, sys; from pathlib import Path; import numpy as np, pandas as pd
from collections import Counter; from scipy.optimize import linear_sum_assignment
D = '/home/duccio/datasets_SINS/derived'; SETS = {'dev': '0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1'.split(), 'val': '2_s1 2_s2 2_s3 2_s4 3_s1 3_s2 18_s1 18_s2 18_s3'.split()}
def why(r):
    if r.speed < .25: return 'track speed < 0.25'
    if r.left_ok == 0: return 'net motion: left the birth place'
    if r.cons_ok == 0: return 'net motion: not consistent'
    if r.motion_ev == 0 and r.cls == '-': return 'no corroboration (KF spread, points)'
    if r.motion_ev == 0: return 'no motion evidence, with class'
    if r.disocc == 1: return 'disocclusion'
    if r.dyn_ticks < r.confirm_ticks: return 'debounce not complete'
    if r.size_ok == 0: return 'size gate'
    return 'other'
for S, W in SETS.items():
    C, ids, sp, tot = Counter(), {}, [], Counter()
    for w in W:
        G = f"{D}/{'scan80_root' if S == 'val' else 'frontcal_root'}/derived/coda_windows/coda{w}_gt.csv"; g = pd.read_csv(G, keep_default_na=False); g = g[g.x != ''].astype({'x': float, 'y': float, 'range': float}).sort_values('t_ns'); g['t'] = g.t_ns / 1e9
        def v(q): t = q.t.to_numpy(); a, b = np.minimum(t + .5, t[-1]), np.maximum(t - .5, t[0]); return pd.Series(np.hypot(*(np.interp(a, t, q[k]) - np.interp(b, t, q[k]) for k in 'xy')) / np.maximum(a - b, .3), index=q.index)
        g['v'] = pd.concat([v(q) for _, q in g.groupby('track_id')]); g = g[(g.range < 20) & (g.range > 1.2)]
        r = pd.read_csv(f'{sys.argv[1]}/{w}/A/t.csv'); r = r[r.status.isin(['dynamic', 'potentially_dynamic', 'coasting_pub'])]; by = dict(tuple(r.groupby('t'))); ts = np.array(sorted(by))
        for t, q in g.groupby('t'):
            k = ts[np.argmin(np.abs(ts - t))]
            if abs(k - t) > .02: continue
            p = by[k]; M = np.hypot(q.x.to_numpy()[:, None] - p.x.to_numpy(), q.y.to_numpy()[:, None] - p.y.to_numpy()); i, j = linear_sum_assignment(np.where(M <= 1, M, 1e3))
            for a, b in zip(i, j):
                if M[a, b] > 1 or q.v.iloc[a] < .5: continue
                x = p.iloc[b]; tot[x.status] += 1
                if x.status == 'potentially_dynamic': c = why(x) + (' | class' if x.cls != '-' else ' | no class'); C[c] += 1; ids.setdefault(c, set()).add((w, x.id)); sp.append((q.v.iloc[a], x.speed))
    print(f'== {S}: moving agents (>= 0.5 m/s) matched, by published state', dict(tot)); n = sum(C.values()); a = np.array(sp)
    print(f'   PD among them: GT speed median {np.median(a[:, 0]):.2f}, SINS own speed median {np.median(a[:, 1]):.2f}; own speed >= 0.25 in {100 * np.mean(a[:, 1] >= .25):.0f}%')
    for c, m in C.most_common(): print(f'   {m:5d} {100 * m / n:4.0f}%  {len(ids[c]):3d} tracks  {c}')
