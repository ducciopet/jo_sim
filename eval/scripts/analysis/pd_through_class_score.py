#!/usr/bin/env python3
"""Tracker replays with the PD earned by motion kept when the class is lost (track_motion_pd_through_class): what each arm publishes as PD. Rule written before: results/dev/pd_through_class_31dec/rule.txt.
Per arm: still rows of the GT with a box (and with a PD box), PD boxes on moving agents, PD boxes on nobody (> 1 m from every annotated agent at any range), D boxes on nobody. Annotated scans, latest output within 0.25 s, Hungarian, 1 m.
usage (evaluation container): pd_through_class_score.py <replays dir> <arm,arm,...>"""
import argparse, json, os, sys; from pathlib import Path; J = Path(__file__).resolve().parents[3]; os.chdir(J); IN, ARMS = sys.argv[1], sys.argv[2].split(','); sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd, coda_eval as C; from collections import Counter; from multiprocessing import Pool; from scipy.optimize import linear_sum_assignment; from harness.ros_io import load_obstacles, load_odometry
B = '/home/duccio/datasets_SINS/derived/inputs30_root/derived/coda_windows'; SETS = {'dev': '0_t1 0_t2 0_t3 10_t1 10_t2 10_t3 10_t4 10_t5 16_t1'.split(), '2/3/18': '2_t1 2_t2 2_t3 2_t4 3_t1 3_t2 18_t1 18_t2 18_t3'.split()}; CFG = json.load(open('eval/results/dev/inputs36_aw/IB_3_2.json'))['config']
def one(w):
    c = argparse.Namespace(**CFG); c.pd_everywhere = True; c.gt = f'{B}/coda{w}_gt.csv'; c.odom = f'{B}/coda{w}_odom'; od = load_odometry(c.odom); gt = C.build_gt(c.gt, od, c)[0]; g = gt[gt.x.notna()]; raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw.x != '']; allp = {t: q[['x', 'y']].to_numpy(float) for t, q in raw.groupby('t_ns')}; R = {}
    for a in ARMS:
        o = load_obstacles(f'{IN}/{w}/bag', topic=f'/{a}/obstacles')[0]; o = o[o.x.notna()]; pt = np.unique(o.t_ns); by = dict(tuple(o.groupby('t_ns'))); n = R[a] = Counter()
        for t, q in g.groupby('t_ns'):
            st = q.state.astype(str).to_numpy(); still, mov = st == 'potentially_dynamic', st == 'dynamic'; n['still rows'] += still.sum(); k = np.searchsorted(pt, t, 'right') - 1
            if k < 0 or t - pt[k] > .25e9: continue
            p = by[pt[k]]; s = p.state.astype(str).to_numpy(); xy = p[['x', 'y']].to_numpy(float); D = np.hypot(*(q[['x', 'y']].to_numpy(float)[:, None] - xy).transpose(2, 0, 1)); i, j = linear_sum_assignment(np.where(D <= 1, D, 1e3)); ok = D[i, j] <= 1; i, j = i[ok], j[ok]
            n['still with a box'] += still[i].sum(); n['still with PD'] += (still[i] & (s[j] == 'potentially_dynamic')).sum(); n['PD on moving'] += (mov[i] & (s[j] == 'potentially_dynamic')).sum()
            far = np.hypot(*(allp[t][:, None] - xy).transpose(2, 0, 1)).min(0) > 1; n['PD on nobody'] += (far & (s == 'potentially_dynamic')).sum(); n['D on nobody'] += (far & (s == 'dynamic')).sum()
    return w, R
if __name__ == '__main__':
    with Pool(9) as P: R = dict(P.map(one, sum(SETS.values(), []), chunksize=1))
    for S, W in SETS.items():
        T = pd.DataFrame({a: sum((R[w][a] for w in W), Counter()) for a in ARMS}).fillna(0).astype(int).T; print(f'== {S}'); print(T.to_string())
        for a in ARMS[1:]: print('  changed windows', a, {w: {k: int(R[w][a][k] - R[w][ARMS[0]][k]) for k in T.columns if R[w][a][k] != R[w][ARMS[0]][k]} for w in W if R[w][a] != R[w][ARMS[0]]})
