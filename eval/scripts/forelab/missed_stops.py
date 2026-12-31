#!/usr/bin/env python3
"""Where each person missed at a ForeLab stop is lost, from the recorded topics of complete runs (nothing recomputed).
Per missed person-instant (stops and matching of stops_score.py: from 1 s after the stop, output within 1 m one-to-one), the first stage that fails within 1 m of the annotated person:
no fused object / object but no track / track published nowhere (its state and class) / published box taken by another person.
usage (evaluation container): missed_stops.py <stops: 0,1,9 or all> <run> ...   -v first = one line per scan"""
import os, sys, runpy; from pathlib import Path; from collections import Counter
J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]; V = A[0] == '-v'; A = A[V:]; want, runs = A[0], A[1:]
sys.argv = ['stops_score.py', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib')
import numpy as np; from scipy.optimize import linear_sum_assignment; from rosbags.highlevel import AnyReader; from harness.ros_io import typestore, stamp_ns, load_obstacles
S, gb, frames = M['S'], M['gb'], M['frames']; K = range(len(S)) if want == 'all' else [int(x) for x in want.split(',')]; ST = {'static', 'dynamic', 'potentially_dynamic', 'tracked'}
def dets(run, topic):
    o = {}
    with AnyReader([Path(run)], default_typestore=typestore()) as r:
        for c, _, raw in r.messages([c for c in r.connections if c.topic == topic]):
            m = r.deserialize(raw, c.msgtype); o[stamp_ns(m.header)] = [(d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size.x, d.bbox.size.y, d.bbox.size.z, d.id, [(h.hypothesis.class_id, h.hypothesis.score) for h in d.results]) for d in m.detections]
    return o, np.array(sorted(o))
near = lambda L, p: min(((float(np.hypot(d[0] - p[0], d[1] - p[1])), d) for d in L), default=(99, None), key=lambda x: x[0])
def lab(d): return '+'.join(c for c, _ in d[6]) or '-'
T = {k: Counter() for k in K}; import pandas as pd; X = {(a, b): (r, v) for a, b, r, v in pd.read_csv(M['G'], usecols=['t_ns', 'track_id', 'range', 'in_fov'])[['t_ns', 'track_id', 'range', 'in_fov']].itertuples(index=False)}
for run in runs:
    F, ft = dets(run, '/sins/dbscan_detector/fused/detections3d'); Q, qt = dets(run, '/sins/tracker/tracks'); P = load_obstacles(run)[0]; P = P[P.state.isin(['dynamic', 'potentially_dynamic'])]; by = dict(tuple(P.groupby('t_ns'))); pt = np.array(sorted(by))
    at = lambda ts, t: ts[max(np.searchsorted(ts, t, 'right') - 1, 0)]
    for k in K:
        s = S[k]
        if V: print(f'--- {run.split("/")[-1]} stop {k}, person {s["i"]}, t {s["t0"] - frames[0] / 1e9:.1f} s, still {s["dur"]:.1f} s')
        for t in np.r_[s['pre'], s['ns']]:
            g = gb[t]; me = g[g.track_id == s['i']]
            if me.empty: continue
            me = me.iloc[0]; p = (me.x, me.y); n = np.searchsorted(pt, t, 'right') - 1; hit = None; pd_ = 99
            if n >= 0 and t - pt[n] <= .25e9:
                q = by[pt[n]]; D = np.hypot(*(g[['x', 'y']].to_numpy(float)[:, None] - q[['x', 'y']].to_numpy(float)).transpose(2, 0, 1)); w = list(g.track_id).index(s['i']); pd_ = D[w].min()
                for u, v in zip(*linear_sum_assignment(np.where(D <= 1, D, 1e6))):
                    if u == w and D[u, v] <= 1: hit = f'{q.state.iloc[v]}#{int(q.track_id.iloc[v])}'
            df, f = near(F[at(ft, t)], p); dq, q_ = near(Q[at(qt, t)], p); late = t >= s['t0'] * 1e9 + 1e9
            if hit: w = 'published'
            elif pd_ <= 1: w = 'published box given to another person'
            elif df > 1: w = 'no object' + (', track there' if dq <= 1 else '')
            elif dq > 1: w = f'object ({lab(f)}) without track'
            else: w = f'track not published ({lab(q_)}; object {lab(f)})'
            if late: T[k][w] += 1
            if V:
                sz = lambda d: f'{d[2]:.1f}x{d[3]:.1f}x{d[4]:.1f}'
                rg, fv = X.get((t, s['i']), (np.nan, '?')); oth = sorted(np.hypot(*(g[g.track_id != s['i']][['x', 'y']].to_numpy(float) - p).T))[:1]
                print(f'{t / 1e9 - s["t0"]:+5.1f} r {rg:4.1f} fov {str(fv)[0]} other {oth[0] if oth else 99:4.1f} | obj {df:4.1f} {sz(f) if f else ""} {lab(f) if f else ""} | trk {dq:4.1f} {q_[5] + " " + sz(q_) + " " + lab(q_) + f" v{q_[6][0][1]:.2f}" if q_ else ""} | {hit or w}')
for k in K: print(f'stop {k:2d} t {S[k]["t0"] - frames[0] / 1e9:4.0f} person {S[k]["i"]}: ' + '; '.join(f'{100 * c / sum(T[k].values()):.0f}% {w}' for w, c in T[k].most_common()))
