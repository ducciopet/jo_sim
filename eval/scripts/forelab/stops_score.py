#!/usr/bin/env python3
"""What is published at each stop, per rep, for several arms; the LOQ's definitions (stops_forelab.py) on ForeLab moving and JRDB bytes. Rule: eval/scripts/final/chain_pdkeep12_aw.sh.
Stop = still (GT <= 0.3 m/s) >= 2 s, no gap >= 0.35 s, after a fully dynamic 1.05 s with >= 8 rows. Missed / PD / D = person-instants from 1 s after the stop. Also PD on moving agents and PD on nobody (> 1 m from every annotated person), whole recording.
usage (evaluation container): stops_score.py <moving|bytes> <json out> <arm>=<run,run,...> ..."""
import argparse, json, os, sys; from pathlib import Path; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]; sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd, coda_eval as ce; from multiprocessing import Pool; from scipy.optimize import linear_sum_assignment; from harness.ros_io import load_obstacles, load_odometry; from harness.tracks import objects
SEQ, OUT = A[:2]; ARMS = {a.split('=')[0]: a.split('=')[1].split(',') for a in A[2:]}; F = 'bags/forelab_loq/prepared_calib/'
G, O, R, N = (F + 'forelab_moving_gt.csv', F + 'odom_forelab_moving', 20., -1) if SEQ == 'moving' else ('bags/jrdb/bytes_gt.csv', 'bags/jrdb/bytes_odom', 15., 1)
ns = argparse.Namespace(camera_only=False, dyn_speed=.3, ignore_undefined=False, min_pts=N, min_range=1.2, pd_everywhere=True, pd_prev_observable=False, range=R, state_buffer=0.)
odom = load_odometry(O); gt, ign, _, _ = ce.build_gt(G, odom, ns); gt = objects(gt); frames = np.sort(gt.t_ns.unique()); gb = dict(tuple(gt.groupby('t_ns')))
raw = pd.read_csv(G, keep_default_na=False); raw = raw[raw.x != '']; allp = {t: q[['x', 'y']].to_numpy(float) for t, q in raw.groupby('t_ns')}; S = []
for i, g in gt.groupby('track_id'):
    s = g.sort_values('t_ns'); t = s.t_ns.to_numpy(float) / 1e9; T = s.t_ns.to_numpy('int64'); d = (s.state == 'dynamic').to_numpy(); k = 0
    while k < len(t):
        if d[k]: k += 1; continue
        j = k
        while j + 1 < len(t) and not d[j + 1] and t[j + 1] - t[j] < .35: j += 1
        pre = (t < t[k]) & (t >= t[k] - 1.05)
        if t[j] - t[k] >= 2 and pre.sum() >= 8 and d[pre].all(): S.append(dict(i=i, t0=t[k], dur=t[j] - t[k], ns=T[k:j + 1], pre=T[pre]))
        k = j + 1
def run(x):
    a, k, p = x; P = objects(load_obstacles(p)[0]); P = P[P.state.isin(['dynamic', 'potentially_dynamic'])]; by = dict(tuple(P.groupby('t_ns'))); pt = np.array(sorted(by)); M = {}; mv = nb = 0
    for t in frames:
        M[t] = {}; n = np.searchsorted(pt, t, 'right') - 1
        if n < 0 or t - pt[n] > .25e9: continue
        g, q = gb[t], by[pt[n]]; pd_ = (q.state == 'potentially_dynamic').to_numpy(); xy = q[['x', 'y']].to_numpy(float); D = np.hypot(*(g[['x', 'y']].to_numpy(float)[:, None] - xy).transpose(2, 0, 1)); nb += (pd_ & (np.hypot(*(allp[t][:, None] - xy).transpose(2, 0, 1)).min(0) > 1)).sum()
        for u, v in zip(*linear_sum_assignment(np.where(D <= 1, D, 1e6))):
            if D[u, v] <= 1: M[t][g.track_id.iloc[u]] = (int(q.track_id.iloc[v]), q.state.iloc[v]); mv += pd_[v] and g.state.iloc[u] == 'dynamic'
    r = []
    for s in S:
        x = [M[t].get(s['i']) for t in s['ns']]; tt = s['ns'] / 1e9 - s['t0']; pre = [M[t][s['i']] for t in s['pre'] if s['i'] in M[t]]; late = [y for y, u in zip(x, tt) if u >= 1]; ids = [y[0] for y in x if y]
        r.append(dict(n=len(late), miss=sum(y is None for y in late), pd=sum(bool(y) and y[1] != 'dynamic' for y in late), d=sum(bool(y) and y[1] == 'dynamic' for y in late), within1=any(y and y[1] != 'dynamic' and u <= 1 for y, u in zip(x, tt)), same=bool(pre and ids and ids[-1] == pre[-1][0]), wasD=any(y[1] == 'dynamic' for y in pre)))
    return a, k, r, int(mv), int(nb)
if __name__ == '__main__':
    with Pool(4) as P: Z = P.map(run, [(a, k, p) for a, v in ARMS.items() for k, p in enumerate(v)], chunksize=1)
    print(f'{SEQ}: {len(S)} stops, {sum(s["dur"] >= 5 for s in S)} of 5 s or more; people {len({s["i"] for s in S})}'); U = {8, 16} if SEQ == 'moving' else set()
    for a in ARMS:
        z = [q for q in Z if q[0] == a]; q = pd.concat([pd.DataFrame(r).assign(rep=k, stop=range(len(S))) for _, k, r, _, _ in z]); f = lambda w: f'missed {w.miss.sum()} of {w.n.sum()} ({100 * w.miss.sum() / w.n.sum():.1f}%) PD {100 * w.pd.sum() / w.n.sum():.0f}% D {100 * w.d.sum() / w.n.sum():.0f}%'
        h = q[q.wasD]; print(f'{a:6s} {f(q)} | was D: PD within 1 s {100 * h.within1.mean():.0f}% same id {100 * h.same.mean():.0f}% | PD on moving {[x[3] for x in z]} on nobody {[x[4] for x in z]}' + (f' | without stops 8, 16: {f(q[~q.stop.isin(U)])}' if U else ''))
    print('missed % per stop (reps)'); print(pd.DataFrame({'t0': [round(s['t0'] - frames[0] / 1e9) for s in S], 'dur': [round(s['dur'], 1) for s in S], **{a: ['/'.join(f'{100 * q[2][n]["miss"] / max(q[2][n]["n"], 1):.0f}' for q in Z if q[0] == a) for n in range(len(S))] for a in ARMS}}).to_string())
    json.dump([dict(arm=a, rep=k, stops=[{k_: (bool(v) if isinstance(v, (bool, np.bool_)) else int(v)) for k_, v in s.items()} for s in r], pd_moving=m, pd_nobody=n) for a, k, r, m, n in Z], open(OUT, 'w'), indent=1)
