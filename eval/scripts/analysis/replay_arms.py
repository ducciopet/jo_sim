#!/usr/bin/env python3
"""e4 of several tracker_node arms recorded side by side in one replay (/<arm>/obstacles), as free_lift.py scores the replays, plus the identity of two arms.
usage (evaluation container): replay_arms.py <PS2 json dir> <replays dir> <window,...> <arm,arm,...> [dbg csv arm to compare with lift csv] [lift csv]"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]; sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_obstacles, load_odometry
from harness.tracks import EMPTY_FRAME_ID, make_tracks
E, D, WS, ARMS = A[0], A[1], A[2].split(','), A[3].split(',')
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); z = C.odom_ground_z(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); R = {}; O = {}
    for a in ARMS:
        pr = load_obstacles(f'{D}/{w}/bag', topic=f'/{a}/obstacles')[0]; O[a] = pr; y, gate, _ = C.joint_ignore(pr, ign, fr, od, z, c)
        S = evaluate(gt, y, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate)).to_dict(); R[a] = (S['fp'], S['fn'], S['idsw'], S['num_gt'])
    k = lambda p: {t: sorted(map(tuple, g[['x', 'y', 'z', 'l', 'w', 'h', 'state']].round(4).astype(str).to_numpy())) for t, g in p.groupby('t_ns')}
    a, b = k(O[ARMS[0]]), k(O[ARMS[1]]); T = set(a) & set(b); R['same'] = (sum(a[t] == b[t] for t in T), len(T), len(a), len(b)); return w, R
if __name__ == '__main__':
    with Pool(9) as P: r = dict(P.map(one, WS, chunksize=1))
    print(f'scans equal between {ARMS[0]} and {ARMS[1]}:', {w: '%d/%d (%d, %d)' % r[w]['same'] for w in WS})
    for a in ARMS:
        fp, fn, sw, N = (sum(r[w][a][i] for w in WS) for i in range(4)); d = {w: sum(r[w][a][:3]) - sum(r[w][ARMS[1]][:3]) for w in WS}
        print(f'{a:4s} MOTA {100 * (1 - (fp + fn + sw) / N):.2f} FP {fp} FN {fn} IDSW {sw}  vs {ARMS[1]}: better {sum(v < 0 for v in d.values())} worse {sum(v > 0 for v in d.values())}', d)
    if len(A) > 4:
        V = []
        for w in WS:
            L = pd.read_csv(f'{D}/{w}/{A[4]}.csv', on_bad_lines='skip', low_memory=False); L = L[(L.free >= 0)][['t', 'x', 'y', 'free']]; q = pd.read_csv(A[5]); q = q[(q.win == w) & q.free.notna()]; L['k'] = L.t.round(3); q['k'] = (q.t_ns / 1e9).round(3); m = q.merge(L, on='k', suffixes=('_py', '')); m = m[np.hypot(m.x - m.x_py, m.y - m.y_py) < .02]; V.append(m)
        V = pd.concat(V); d = V.free - V.free_py; print(f'free share, node vs Python on {len(V)} boxes: median difference {d.median():.3f}, |difference| > 0.1 on {(d.abs() > .1).mean():.3f}, same side of 0.5 {((V.free >= .5) == (V.free_py >= .5)).mean():.3f}', {f'py>=.5 {i} node>=.5 {j}': int((((V.free_py >= .5) == i) & ((V.free >= .5) == j)).sum()) for i in (True, False) for j in (True, False)})
