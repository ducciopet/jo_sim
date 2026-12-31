#!/usr/bin/env python3
"""How much can the PD state show on CODa? For every still row (GT speed < 0.3 m/s, outside +-0.5 s of a change, 1.2-20 m) of a run: is it published, with which state, and what evidence could SINS have had
(in a camera view now or earlier in the window / seen moving at least 2 s / neither). Also the STOPS: a moving agent that had a D box in the last second before it stops for at least 2 s: share with a PD box, a D box,
nothing, 1, 2, 3, 5 s later; and PD boxes on moving agents, by GT speed. Matching: Hungarian, 1 m, latest output within 0.25 s, annotated scans. Pure evaluation of existing runs.
usage (evaluation container): still_agents_reach.py <runs dir with <a>/<w>_r1/<a>_v2_coda<w>> <arm> <windows root> <window letter> [json out]"""
import argparse, json, sys, os; from pathlib import Path; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]; sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd, coda_eval as C; from collections import Counter; from scipy.optimize import linear_sum_assignment; from harness.ros_io import load_obstacles, load_odometry
RUNS, ARM, ROOT, L = A[:4]; SETS = {'dev': '0_1 0_2 0_3 10_1 10_2 10_3 10_4 10_5 16_1'.split(), 'val': '2_1 2_2 2_3 2_4 3_1 3_2 18_1 18_2 18_3'.split()}
BASE = json.load(open('eval/results/dev/inputs36_aw/IB_3_2.json'))['config']; OUT = {}
for S, W in SETS.items():
    rows = Counter(); ag = {}; stops = Counter(); nst = 0; onmov = Counter(); cls = Counter(); pub = Counter()
    for w0 in W:
        w = w0.replace('_', '_' + L); c = argparse.Namespace(**BASE); c.pd_everywhere = True; c.gt = f'{ROOT}/coda{w}_gt.csv'; c.odom = f'{ROOT}/coda{w}_odom'; od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c)
        raw = pd.read_csv(c.gt, keep_default_na=False); raw['id'] = raw.track_id.astype(str); raw = raw[raw.x != '']; g = gt[gt.x.notna()].copy(); g['id'] = g.track_id.astype(str)
        fov = dict(zip(zip(raw.id, raw.t_ns), raw.in_fov.astype(str) == 'True')); g['fov'] = [fov.get(k, False) for k in zip(g.id, g.t_ns)]; cl = dict(zip(raw.id, raw['class'])); 
        o = load_obstacles(f'{RUNS}/{ARM}/{w}_r1/{ARM}_v2_coda{w}', topic=None)[0]; o = o[o.x.notna()]; pt = np.unique(o.t_ns); by = dict(tuple(o.groupby('t_ns'))); lab = {}
        for t, q in g.groupby('t_ns'):
            k = np.searchsorted(pt, t, 'right') - 1
            if k < 0 or t - pt[k] > .25e9: continue
            p = by[pt[k]]; D = np.hypot(q.x.to_numpy()[:, None] - p.x.to_numpy(), q.y.to_numpy()[:, None] - p.y.to_numpy()); i, j = linear_sum_assignment(np.where(D <= 1, D, 1e3))
            for a, b in zip(i, j):
                if D[a, b] <= 1: lab[q['id'].iloc[a], t] = str(p.state.iloc[b])
        for id_, q in g.sort_values('t_ns').groupby('id'):
            t = q.t_ns.to_numpy(); st = q.state.astype(str).to_numpy(); mv = st == 'dynamic'; pdm = st == 'potentially_dynamic'; seen = np.maximum.accumulate(q.fov.to_numpy(bool)); dt = np.minimum(np.diff(t, prepend=t[0]) / 1e9, .3); walked = np.cumsum(dt * mv) >= 2
            for n in np.flatnonzero(pdm):
                e = 'in view now' if q.fov.iloc[n] else 'in view earlier' if seen[n] else 'moved >= 2 s' if walked[n] else 'no evidence'; s = lab.get((id_, t[n]), 'missed'); rows[e, s] += 1; ag.setdefault(e, set()).add((w, id_)); cls[e, cl.get(id_, '?')] += 1; pub[e, cl.get(id_, '?')] += s != 'missed'
            sp = np.hypot(*(np.interp(t + 5e8, t, q[k].to_numpy(float)) - np.interp(t - 5e8, t, q[k].to_numpy(float)) for k in 'xy')) / np.maximum((np.minimum(t + 5e8, t[-1]) - np.maximum(t - 5e8, t[0])) / 1e9, .1)
            for n in np.flatnonzero(mv):
                if lab.get((id_, t[n])) == 'potentially_dynamic': onmov['< 0.5' if sp[n] < .5 else '0.5-1' if sp[n] < 1 else '> 1' if sp[n] >= 1 else '?'] += 1
            for n in range(1, len(q)):   # stops
                if not pdm[n] or pdm[n - 1]: continue
                pre = (t < t[n]) & (t >= t[n] - 1.6e9) & mv; end = n
                while end + 1 < len(q) and pdm[end + 1]: end += 1
                if not pre.any() or t[end] - t[n] < 1.5e9 or not any(lab.get((id_, x)) == 'dynamic' for x in t[pre]): continue
                nst += 1
                for h in (1, 2, 3, 5):
                    m = np.flatnonzero(np.abs(t - (t[n] + (h - .5) * 1e9)) < .06e9)
                    if len(m) and m[0] <= end: stops[h, lab.get((id_, t[m[0]]), 'missed')] += 1
    print(f'== {S} {ARM}'); T = pd.Series(rows).unstack(fill_value=0); T['agents'] = [len(ag[e]) for e in T.index]; T['% published'] = (100 * (1 - T.get('missed', 0) / T.drop(columns='agents').sum(axis=1))).round(1); print(T.to_string())
    for e in T.index: print('  classes', e, {k: f'{n} rows, {100 * pub[x, k] / n:.0f}% published' for (x, k), n in cls.most_common() if x == e and n > 40})
    print(' stops of agents tracked as D before:', nst); print(pd.Series(stops).unstack(fill_value=0).rename_axis('s after the stop').to_string() if stops else ''); print(' PD boxes on moving agents by GT speed:', dict(onmov)); OUT[S] = dict(rows={'|'.join(k): v for k, v in rows.items()}, agents={k: len(v) for k, v in ag.items()}, stops={f'{h}|{s}': n for (h, s), n in stops.items()}, n_stops=nst, pd_on_moving=dict(onmov))
if len(A) > 4: json.dump(OUT, open(A[4], 'w'), indent=1)
