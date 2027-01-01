#!/usr/bin/env python3
"""Missed instants where the published box within 1 m goes to another person: is it really one object for two people, or does the missed person have an own object (and track) that is not published?
Fused object / track nearest to each of the two people (the missed one and the one that got the box). usage (evaluation container): shared_box.py <run>"""
import os, sys, runpy; from pathlib import Path; from collections import Counter
J = Path(__file__).resolve().parents[3]; os.chdir(J); run = sys.argv[1]
sys.argv = ['missed_stops.py', 'all']; L = runpy.run_path(str(J / 'eval/scripts/forelab/missed_stops.py'), run_name='lib')
import numpy as np; from scipy.optimize import linear_sum_assignment
S, gb, dets, load = L['S'], L['gb'], L['dets'], L['load_obstacles']; F, ft = dets(run, '/sins/dbscan_detector/fused/detections3d'); Q, qt = dets(run, '/sins/tracker/tracks')
P = load(run)[0]; P = P[P.state.isin(['dynamic', 'potentially_dynamic'])]; by = dict(tuple(P.groupby('t_ns'))); pt = np.array(sorted(by)); at = lambda ts, t: ts[max(np.searchsorted(ts, t, 'right') - 1, 0)]
def pick(D, a, b):   # one-to-one nearest objects of the two people, within 0.5 m
    if not D: return None, None
    E = np.array([[np.hypot(d[0] - p[0], d[1] - p[1]) for d in D] for p in (a, b)]); r = [None, None]
    for u, v in zip(*linear_sum_assignment(np.where(E <= .5, E, 1e6))):
        if E[u, v] <= .5: r[u] = D[v]
    return r
C = {}
for k, s in enumerate(S):
    for t in s['ns']:
        if t < s['t0'] * 1e9 + 1e9: continue
        g = gb[t]; X = g[['x', 'y']].to_numpy(float); w = list(g.track_id).index(s['i']); n = np.searchsorted(pt, t, 'right') - 1
        if n < 0 or t - pt[n] > .25e9: continue
        q = by[pt[n]][['x', 'y']].to_numpy(float); D = np.hypot(*(X[:, None] - q).transpose(2, 0, 1)); m = {v: u for u, v in zip(*linear_sum_assignment(np.where(D <= 1, D, 1e6))) if D[u, v] <= 1}
        if w in m.values() or D[w].min() > 1: continue
        o = m.get(int(D[w].argmin()))
        if o is None: continue
        f, _ = pick(F[at(ft, t)], X[w], X[o]); z, _ = pick(Q[at(qt, t)], X[w], X[o])
        c = 'no own object (one object for two, or none)' if f is None else 'own object, no own track' if z is None else f'own object and own track, track {"+".join(c for c, _ in z[6])}'
        C.setdefault(k, Counter())[c] += 1
T = sum(C.values(), Counter()); print(run.split('/')[-1], sum(T.values()), dict(T.most_common()))
for k, c in C.items():
    if sum(c.values()) >= 5: print('  stop', k, dict(c.most_common()))
