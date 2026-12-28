#!/usr/bin/env python3
"""Second step of the study of the movers called static (28/12, rule in results/dev/movers_27dec/rule.txt): the boxes a replay arm calls dynamic and arm b does not, kept only if their
place was seen free (majority of points x scans, hidden left out; no answer when mostly hidden, MOSTLY_HIDDEN=keep = the second step, without this). Prints how free / occupied tells true from false, then e4 of: the arm, the arm with the rule. No learned model.
usage (evaluation container): seen_free.py <PS2 json dir> <replays dir> <window,...> <arm,arm,...> <out csv.gz>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, WS, ARMS, OUT = sys.argv[1:6]; ARMS = ARMS.split(','); sys.argv = ['x', '-', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis'), str(J / 'eval/diagnostics/free_space')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from first_vote import Ann
sys.argv = ['x', '-', '-', '-']
from free_before import image, A7
from free_space_probe import read_odom, scans
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_obstacles, load_odometry
from harness.tracks import EMPTY_FRAME_ID
def released(p, b):
    B = {t: g[['x', 'y']].to_numpy() for t, g in b[b.state == 'dynamic'].groupby('t_ns')}; q = p[p.state == 'dynamic']
    return [i for i, t, x, y in zip(q.index, q.t_ns, q.x, q.y) if t not in B or np.hypot(B[t][:, 0] - x, B[t][:, 1] - y).min() > .5]
def drop(p, idx):
    q = p.drop(index=idx); gone = p.loc[idx].drop_duplicates('t_ns'); gone = gone[~gone.t_ns.isin(set(q.t_ns))].copy()
    if len(gone): gone['track_id'] = EMPTY_FRAME_ID; gone[['x', 'y', 'z', 'l', 'w', 'h']] = np.nan; q = pd.concat([q, gone])
    return q.sort_values('t_ns', kind='stable').reset_index(drop=True)
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); z = C.odom_ground_z(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); an = Ann(c)
    PR = {a: load_obstacles(f'{D}/{w}/bag', topic=f'/{a}/obstacles')[0].reset_index(drop=True) for a in ['b'] + ARMS}; Q = []
    for a in ARMS: i = released(PR[a], PR['b']); Q.append(PR[a].loc[i].assign(arm=a, row=i))
    Q = pd.concat(Q, ignore_index=True); Q['rng'] = C.robot_dist(Q, od); F = np.full((len(Q), 4), 0); by = {t: g for t, g in Q[(Q.rng < 21)].groupby('t_ns')}; tk = np.array(sorted(by)); T_bv = np.array(json.load(open(c.gt[:-4] + '.json'))['T_base_velodyne']); T, M = read_odom(c.odom); H = []
    for ts, q in scans(c.gt[:-7]):
        q = q[np.isfinite(q).all(1)]; q = q[np.linalg.norm(q, axis=1) > .8]; P = M[int(np.argmin(np.abs(T - ts)))] @ T_bv; H.append((ts, image(q), P)); H = H[-66:]
        if not len(tk) or np.abs(tk - ts).min() > 2e6: continue
        G = q[np.hypot(q[:, 0], q[:, 1]) < 26] @ P[:3, :3].T + P[:3, 3]; done = {}
        for r in by[int(tk[np.argmin(np.abs(tk - ts))])].itertuples():
            key = (r.x, r.y, r.l, r.w)
            if key in done: F[r.Index] = done[key]; continue
            cs, sn = np.cos(r.yaw), np.sin(r.yaw); dx, dy = G[:, 0] - r.x, G[:, 1] - r.y; u = G[(np.abs(cs * dx + sn * dy) <= r.l / 2 + .05) & (np.abs(-sn * dx + cs * dy) <= r.w / 2 + .05) & (np.abs(G[:, 2] - r.z) <= r.h / 2)]; u = u[::max(1, len(u) // 100)]; lo = max(.5, max(r.l, r.w) / max(np.hypot(r.vx, r.vy), .25)); f = np.zeros(4, int)
            for h in H[::-1]:
                lag = (ts - h[0]) / 1e9
                if lag < lo - .02 or lag > lo + 3.02 or not len(u): continue
                p = (u - h[2][:3, 3]) @ h[2][:3, :3]; rr = np.linalg.norm(p, axis=1); I = h[1][((np.arctan2(p[:, 1], p[:, 0]) + np.pi) / A7).astype(int), ((np.arcsin(p[:, 2] / rr) + np.pi / 2) / A7).astype(int)]; m = np.maximum(.3, .02 * rr); f += [(np.isfinite(I) & (I > rr + m)).sum(), (np.abs(I - rr) <= m).sum(), (I < rr - m).sum(), np.isinf(I).sum()]
            F[r.Index] = done[key] = f
    Q[['free', 'occ', 'hidden', 'none']] = F; Q['keep'] = (Q.free > Q.occ) & (Q.free + Q.occ >= 5) & (np.isin(os.environ.get('MOSTLY_HIDDEN', 'silent'), 'keep') | (Q.hidden <= Q.free + Q.occ)); m = [an.near(*r) for r in Q[['t_ns', 'x', 'y']].itertuples(index=False)]; Q['d'] = [np.nan if i is None else i[0] for i in m]; Q['fov'] = [i is not None and i[3] for i in m]
    def sc(p): y, gate, _ = C.joint_ignore(p, ign, fr, od, z, c); s = evaluate(gt, y, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate)).to_dict(); return s['fp'], s['fn'], s['idsw'], s['num_gt']
    R = {'b': sc(PR['b'])}
    for a in ARMS: R[a] = sc(PR[a]); R[a + '+free'] = sc(drop(PR[a], Q[(Q.arm == a) & ~Q.keep].row.tolist()))
    return Q.assign(win=w), R
if __name__ == '__main__':
    W = WS.split(',')
    with Pool(9) as P: r = P.map(one, W, chunksize=1)
    A = pd.concat([x[0] for x in r]); A.to_csv(OUT, index=False, float_format='%.3f'); V = A[(A.rng <= 20) & A.d.notna()].copy(); V['truth'] = np.where(V.d <= .5, 'agent', np.where(V.d > 1, 'nothing', 'edge'))
    print('boxes released by each arm, on an agent / on nothing, and share kept by the rule'); print(V.groupby(['arm', 'truth']).keep.agg(['size', 'mean']).round(2).to_string()); s = V.free + V.occ; print('median share hidden', (V.hidden / (s + V.hidden + V.none).clip(lower=1)).groupby([V.arm, V.truth]).median().round(2).to_dict()); b = {w: sum(x[1]['b'][:3]) for w, x in zip(W, r)}
    for a in r[0][1]: fp, fn, sw, n = (sum(x[1][a][i] for x in r) for i in range(4)); d = {w: sum(x[1][a][:3]) - b[w] for w, x in zip(W, r)}; print(f'{a:10s} MOTA {100 * (1 - (fp + fn + sw) / n):.2f} FP {fp} FN {fn} IDSW {sw} errors vs b {sum(d.values()):+d} better {sum(v < 0 for v in d.values())} worse {sum(v > 0 for v in d.values())}', d)
