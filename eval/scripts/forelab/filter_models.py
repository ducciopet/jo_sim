#!/usr/bin/env python3
"""Constant acceleration (the tracker's filter) against constant velocity on the box centres SINS observed on annotated people, ForeLab moving (tracker log of replays; matching of the log kept, so only the filter changes).
Models, fixed before the run, nothing tuned:
  CA       the tracker's: q pos .05, vel .15, acc .10 per scan, r .02
  CA0      the same, acceleration dropped once unseen (track_coast_no_acceleration); differs from CA only when predicting ahead
  CV       the same numbers, no acceleration state
  CVphys   constant velocity, process noise of a random acceleration of 1 m/s^2 (a person starting or stopping), exact in dt; r .02
Against the annotated person: planar speed error; speed given to people who stand still (share over 0.25 m/s, the dynamic bar); where the person is expected after 1 and 2 s unseen; time from the stop to speed < 0.25 m/s, and from the start to > 0.25.
usage (evaluation container): filter_models.py <csv> ..."""
import os, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd
G = {i: (q.t_ns.to_numpy(float) / 1e9, q.x.to_numpy(float), q.y.to_numpy(float), (q.state == 'dynamic').to_numpy()) for i, q in M['gt'].sort_values('t_ns').groupby('track_id')}; R = .02; NAMES = ['CA', 'CA0', 'CV', 'CVphys']
def at(i, t):   # annotated position at t; nan over holes > 0.35 s
    T, X, Y, _ = G[i]; k = np.clip(np.searchsorted(T, t), 1, len(T) - 1); bad = (T[k] - T[k - 1] > .35) | (t < T[0]) | (t > T[-1]); return np.where(bad, np.nan, np.interp(t, T, X)), np.where(bad, np.nan, np.interp(t, T, Y))
def filt(t, z, m):
    n = 3 if m == 'CA' else 2; x = np.zeros((n, 2)); x[0] = z[0]; P = np.eye(n) * .25; out = np.zeros((len(t), 3, 2)); out[0, 0] = z[0]
    for k in range(1, len(t)):
        d = t[k] - t[k - 1]; F = np.eye(n); F[0, 1] = d
        if n == 3: F[0, 2] = d * d / 2; F[1, 2] = d
        Q = np.diag([.05, .15, .10][:n]) if m != 'CVphys' else np.array([[d**4 / 4, d**3 / 2], [d**3 / 2, d * d]])
        x = F @ x; P = F @ P @ F.T + Q; K = P[:, 0] / (P[0, 0] + R); x = x + np.outer(K, z[k] - x[0]); P = P - np.outer(K, P[0]); out[k, :n] = x
    return out
def one(p):
    L = pd.read_csv(p, on_bad_lines='skip', low_memory=False, usecols='t id ox oy x y confirmed matched speed'.split()); L = L[L.matched == 1].sort_values(['id', 't'], kind='stable'); rows = []
    for _, g in L.groupby('id'):
        if len(g) < 15: continue
        t = g.t.to_numpy(); z = g[['ox', 'oy']].to_numpy(); E = {i: np.hypot(*(np.array(at(i, t)) - z.T)) for i in G}; who = min(E, key=lambda i: np.nanmean(np.where(np.isnan(E[i]), 9, E[i]))); on = E[who] < .5
        cut = np.flatnonzero((np.diff(t) > .25) | (on[1:] != on[:-1])) + 1
        for s in np.split(np.arange(len(t)), cut):
            if len(s) < 15 or not on[s[0]]: continue
            a, b = np.array(at(who, t[s] + .5)), np.array(at(who, t[s] - .5)); v = np.hypot(*(a - b)); k = np.searchsorted(G[who][0], t[s]).clip(0, len(G[who][0]) - 1); r = pd.DataFrame(dict(t=t[s], who=who, v=v, dyn=G[who][3][k], log=g.speed.to_numpy()[s], k=np.arange(len(s)))); now = np.array(at(who, t[s]))
            for m in NAMES:
                f = filt(t[s], z[s], 'CA' if m == 'CA0' else m); r[m + '_v'] = np.hypot(f[:, 1, 0], f[:, 1, 1])
                for h in (1, 2): e = f[:, 0].T + h * f[:, 1].T + (h * h / 2 * f[:, 2].T if m == 'CA' else 0) - np.array(at(who, t[s] + h)); r[f'{m}_p{h}'] = np.hypot(*e)
            rows.append(r.assign(seg=f'{p}{g.id.iloc[0]}_{s[0]}'))
    return pd.concat(rows)
if __name__ == '__main__':
    with Pool(6) as P: D = pd.concat(P.map(one, A, chunksize=1))
    D = D[D.k >= 10]; mv, st = D[D.dyn & (D.v >= .3)], D[~D.dyn & (D.v < .15)]; print(f'rows on a walking person {len(mv)}, on a still one {len(st)}; CA against the speed in the log, median difference {np.median(abs(D.CA_v - D.log)):.3f} m/s')
    T = pd.DataFrame({m: {'walking: speed error median': (mv[m + '_v'] - mv.v).abs().median(), 'walking: speed error p90': (mv[m + '_v'] - mv.v).abs().quantile(.9), 'walking: speed under 0.25 %': 100 * (mv[m + '_v'] < .25).mean(), 'still: speed median': st[m + '_v'].median(), 'still: speed p90': st[m + '_v'].quantile(.9), 'still: speed over 0.25 %': 100 * (st[m + '_v'] >= .25).mean(),
        **{f'{w}: expected place after {h} s, error {n}': q[f'{m}_p{h}'].quantile(x) for w, q in (('walking', mv), ('still', st)) for h in (1, 2) for n, x in (('median', .5), ('p90', .9))}} for m in NAMES}); 
    for lab, sgn in (('stop: s to fall under 0.25', True), ('start: s to rise over 0.25', False)):
        res = {m: [] for m in NAMES}
        for _, g in D.groupby('seg'):
            d = g.dyn.to_numpy(); t = g.t.to_numpy()
            for k in np.flatnonzero(d[1:] != d[:-1]) + 1:
                if d[k] == sgn or k < 8 or k + 20 > len(d) or not (d[k - 8:k] == sgn).all() or not (d[k:k + 15] != sgn).all(): continue
                for m in NAMES:
                    w = g[m + '_v'].to_numpy()[k - 8:k + 20]; u = (w < .25) if sgn else (w >= .25); q = np.flatnonzero(~u); q = q[q < 23]; e = (q[-1] + 1) if len(q) and sgn else (np.flatnonzero(u)[0] if u.any() else 27); res[m].append(t[k - 8 + min(e, 27)] - t[k])
        T.loc[lab + f' median (n {len(res["CA"])})'] = {m: np.median(x) if x else np.nan for m, x in res.items()}
    pd.set_option('display.width', 200); print(T.round(3).to_string())
