#!/usr/bin/env python3
"""Scores of the tracker replays with the place "seen empty" over several scans (rule in results/dev/free_scans_30dec/rule.txt, written before). e4, annotated scans only. Arms in one bag: /<arm>/obstacles.
usage (evaluation container): free_scans_score.py <replays dir, .../<window>/bag> <arm,arm,...: first = base> [json out]"""
import argparse, json, os, sys; from pathlib import Path; J = Path(__file__).resolve().parents[3]; os.chdir(J); IN, ARMS = sys.argv[1], sys.argv[2].split(','); OUT = sys.argv[3] if len(sys.argv) > 3 else None; sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, coda_eval as C; from multiprocessing import Pool; from harness.metrics import EvalConfig, evaluate; from harness.ros_io import load_obstacles, load_odometry
B = '/home/duccio/datasets_SINS/derived/inputs30_root/derived/coda_windows'; SETS = {'dev': '0_t1 0_t2 0_t3 10_t1 10_t2 10_t3 10_t4 10_t5 16_t1'.split(), 'unseen': '2_t1 2_t2 2_t3 2_t4 3_t1 3_t2 18_t1 18_t2 18_t3'.split()}; CFG = json.load(open('eval/results/dev/inputs36_aw/IB_3_2.json'))['config']
def one(w):
    c = argparse.Namespace(**CFG); c.gt = f'{B}/coda{w}_gt.csv'; c.odom = f'{B}/coda{w}_odom'; od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); R, K = {}, {}
    for a in ARMS:
        o = load_obstacles(f'{IN}/{w}/bag', topic=f'/{a}/obstacles')[0]; p, gate, _ = C.joint_ignore(o, ign, fr, od, z, c); R[a] = {}
        for m in ('full', 'dynamic_only'): s = evaluate(gt, p, EvalConfig(match_dist=c.match_dist, label_mode=m, skip_missing_gt=False, frame_times=None, pred_gate_fn=gate, grid_times=fr / 1e9)).to_dict(); R[a][m] = [int(s[k]) for k in ('fp', 'fn', 'idsw', 'num_gt')]
        K[a] = {t: sorted(map(tuple, g[['x', 'y', 'z', 'l', 'w', 'h', 'state']].round(3).astype(str).to_numpy())) for t, g in o.groupby('t_ns')}
    b = K[ARMS[0]]; R['same'] = {a: [sum(b[t] == K[a].get(t) for t in b), len(b)] for a in ARMS[1:]}; return w, R
if __name__ == '__main__':
    with Pool(9) as P: R = dict(P.map(one, sum(SETS.values(), []), chunksize=1))
    if OUT: json.dump(R, open(OUT, 'w'), indent=1)
    for a in ARMS[1:]: print(f'scans equal to {ARMS[0]}: {a}', '%d of %d' % tuple(np.sum([R[w]['same'][a] for w in R], 0)))
    for S, W in SETS.items():
        for m in ('full', 'dynamic_only'):
            for a in ARMS: q = np.sum([R[w][a][m] for w in W], 0); d = {w: sum(R[w][a][m][:3]) - sum(R[w][ARMS[0]][m][:3]) for w in W}; print(f'{S:6s} {m:12s} {a:3s} errors {q[:3].sum()} MOTA {100 * (1 - q[:3].sum() / q[3]):.2f} fp fn idsw {q[:3].tolist()} | better {sum(x < 0 for x in d.values())} worse {sum(x > 0 for x in d.values())} |', {w: x for w, x in d.items() if x})
