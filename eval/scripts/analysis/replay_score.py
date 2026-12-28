#!/usr/bin/env python3
"""e4 of the arms of a tracker-only replay against its first arm, per window, and where the boxes that change fall (annotated agent within 1 m or inside its box + 0.5 m / nothing).
usage (evaluation container): replay_score.py <PS2 json dir> <replays dir> <window,...> <base arm,arm,...>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, WS, ARMS = sys.argv[1:5]; ARMS = ARMS.split(','); sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_obstacles, load_odometry
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); z = C.odom_ground_z(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != '']; raw = raw.astype({q: float for q in 'x y l w yaw'.split()}); A = dict(list(raw.groupby('t_ns'))); fk = np.array(sorted(A)); R, N = {}, {}; base = None
    for a in ARMS:
        p = load_obstacles(f'{D}/{w}/bag', topic=f'/{a}/obstacles')[0]; y, gate, _ = C.joint_ignore(p, ign, fr, od, z, c); s = evaluate(gt, y, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate)).to_dict(); R[a] = (s['fp'], s['fn'], s['idsw'], s['num_gt']); q = p[p.state == 'dynamic']
        if base is None: base = {t: g[['x', 'y']].to_numpy() for t, g in q.groupby('t_ns')}; continue
        n = dict(agent=0, nothing=0, boxes=len(q)); ids = {'agent': set(), 'nothing': set()}
        for t, g in q.groupby('t_ns'):
            o = base.get(t); V = A.get(fk[np.argmin(np.abs(fk - t))])
            for b in g.itertuples():
                if o is not None and np.hypot(o[:, 0] - b.x, o[:, 1] - b.y).min() <= .5: continue
                cs, sn = np.cos(V.yaw), np.sin(V.yaw); dx, dy = b.x - V.x, b.y - V.y; on = ((np.abs(cs * dx + sn * dy) <= V.l / 2 + .5) & (np.abs(-sn * dx + cs * dy) <= V.w / 2 + .5) | (np.hypot(dx, dy) <= 1)).any(); k = 'agent' if on else 'nothing'; n[k] += 1; ids[k].add(b.track_id)
        N[a] = (n['agent'], len(ids['agent']), n['nothing'], len(ids['nothing']))
    return R, N
if __name__ == '__main__':
    W = WS.split(',')
    with Pool(9) as P: r = P.map(one, W, chunksize=1)
    for a in ARMS:
        fp, fn, sw, n = (sum(x[0][a][i] for x in r) for i in range(4)); d = {w: sum(x[0][a][:3]) - sum(x[0][ARMS[0]][:3]) for w, x in zip(W, r)}
        print(f'{a:5s} MOTA {100 * (1 - (fp + fn + sw) / n):.2f} FP {fp} FN {fn} IDSW {sw} errors {fp + fn + sw} ({sum(d.values()):+d}) better {sum(v < 0 for v in d.values())} worse {sum(v > 0 for v in d.values())}', d)
        if a != ARMS[0]: k = [sum(x[1][a][i] for x in r) for i in range(4)]; print(f'      new dynamic boxes: on an annotated agent {k[0]} ({k[1]} tracks), on nothing {k[2]} ({k[3]} tracks)', {w: x[1][a] for w, x in zip(W, r) if any(x[1][a])})
