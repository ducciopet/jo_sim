#!/usr/bin/env python3
"""e4 score of vehicle_box.py on the recorded PS2 runs (dev 9x5, unseen 9x3). The BASE arm is asserted equal to the scored JSONs.
usage (evaluation container): vehicle_box_eval.py <dir with the <set>_<window>_<rep>.pkl track tables, class column included> <out csv> [modes]"""
import argparse, json, sys, os
from multiprocessing import Pool
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import coda_eval as C, vehicle_box as VB
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_odometry
from harness.tracks import make_tracks
S, OUT = sys.argv[1:3]; MODES = sys.argv[3:] or ['J', 'M', 'MI', 'P', 'Q', 'QI', 'R', 'RI', 'ORACLE']; SMALL = ('Pedestrian', 'Bike', 'Scooter', 'Horse', 'Skateboard')
JOBS = [('dev', 'pairsplit2_aw', w, k) for w in 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split() for k in range(1, 6)] + [('new', 'pairsplit2_new_aw', w, k) for w in '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split() for k in range(1, 4)]
def oracle(p, gtcsv):
    g = pd.read_csv(gtcsv, keep_default_na=False); g = g[(g['class'] != '') & ~g['class'].isin(SMALL)].astype({q: float for q in 'x y l w yaw'.split()}); by = dict(tuple(g.groupby('t_ns'))); T = np.sort(np.array(list(by))); q = p.reset_index(drop=True); X = q[['x', 'y']].to_numpy(float).copy(); keep = np.ones(len(q), bool)
    if not len(T): return q, {}
    for t, I in q.groupby('t_ns').indices.items():
        tt = T[np.argmin(abs(T - t))]
        if abs(int(tt) - int(t)) > 6e7: continue
        for z in by[tt].itertuples():
            L = [i for i in I if q['class'][i] in VB.VEH + ('',) and np.isfinite(X[i, 0]) and VB.on((z.x, z.y, z.l, z.w, z.yaw), q.x[i], q.y[i], .5)]
            if L: h = max(L, key=lambda i: q.score[i]); X[h] = z.x, z.y; keep[[i for i in L if i != h]] = False
    q[['x', 'y']] = X; return q[keep], {}
def one(j):
    s, d, w, k = j; js = json.load(open(f"eval/results/dev/{d}/e4/PS2/e3/PS2{'' if k == 1 else 'r' + str(k)}_{w}.json")); c = argparse.Namespace(**js['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); p0 = pd.read_pickle(f'{S}/{d}_{w}_{k}.pkl'); R = []
    for m in ['BASE'] + MODES:
        p, st = (p0, {}) if m == 'BASE' else oracle(p0, c.gt) if m == 'ORACLE' else VB.complete(p0, od, m)
        p = make_tracks(p.assign(**{'class': ''}).to_dict('records')); q, gate, _ = C.joint_ignore(p, ign, fr, od, z, c)
        M = evaluate(gt, q, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate)).to_dict()
        if m == 'BASE': B = js['metrics']['full']; assert all(M[a] == B[a] for a in ('fp', 'fn', 'idsw', 'num_gt')), (j, [(M[a], B[a]) for a in ('fp', 'fn', 'idsw')])
        R.append(dict(set=s, w=w, k=k, mode=m, fp=M['fp'], fn=M['fn'], idsw=M['idsw'], num_gt=M['num_gt'], idf1=M['idf1'], motp=M['motp'], **st))
    return R
if __name__ == '__main__':
    with Pool(12) as P: A = pd.DataFrame(sum(P.map(one, JOBS, chunksize=1), []))
    A['err'] = A.fp + A.fn + A.idsw; A.to_csv(OUT, index=False); pd.set_option('display.width', 220)
    for s, D in A.groupby('set'):
        b = D[D['mode'] == 'BASE'].set_index(['w', 'k']).err; nk = D.k.nunique(); print('\n==', s, 'reps', nk)
        for m in ['BASE'] + MODES:
            q = D[D['mode'] == m].set_index(['w', 'k']); e = q.err - b; pk = 100 * (1 - q.groupby('k').err.sum() / q.groupby('k').num_gt.sum()); print(f"{m:7s} MOTA {pk.mean():.2f}  FP {q.fp.sum()/nk:.0f} FN {q.fn.sum()/nk:.0f} IDSW {q.idsw.sum()/nk:.0f}  IDF1(mean) {100*q.idf1.mean():.1f} better/worse/tie {(e<0).sum()}/{(e>0).sum()}/{(e==0).sum()}  " + (f"completed {q.completed.sum()/nk:.0f} joined {q.joined.sum()/nk:.0f}" if m != 'BASE' and m != 'ORACLE' else ''))
        if s == 'dev': E = D.pivot_table(index='w', columns='mode', values='err').round(0); print(E[['BASE'] + MODES].to_string())
