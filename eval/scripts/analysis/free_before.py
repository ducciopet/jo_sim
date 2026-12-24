#!/usr/bin/env python3
"""Large unclassified tracks called static although they move (24/12): was the place they now fill SEEN EMPTY before they got there? No learned model.
Candidates: tracks of /sins/tracker/tracks called static, no class, over the size gate, all motion tests passed (reconstructed, static_reasons.py). For each, the scan taken when the
box was one body length back (speed x lag = longest side, 0.5-3 s), as a 0.7 deg range image (nearest return): each point of the box now is free (that ray went > max(0.3 m, 2%)
further), occupied (same range), hidden (nearer return) or unknown (no return). ego = own travel in the last 3 s net of the robot's, over the longest side (today's exemption asks >= 1).
usage (evaluation container): free_before.py <PS2 json dir> <arm dir> <out csv.gz>"""
import argparse, glob, json, os, sys
from collections import defaultdict
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, OUT = sys.argv[1:4]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis'), str(J / 'eval/diagnostics/free_space')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from first_vote import Ann
from free_space_probe import read_odom, scans
from vehicle_box_live2 import read
from harness.ros_io import load_odometry, stamp_ns, yaw_from_quat
A7 = np.radians(.7); NA = int(2 * np.pi / A7) + 1
def image(q):
    r = np.linalg.norm(q, axis=1); a = ((np.arctan2(q[:, 1], q[:, 0]) + np.pi) / A7).astype(int); e = ((np.arcsin(q[:, 2] / np.maximum(r, 1e-6)) + np.pi / 2) / A7).astype(int); I = np.full((NA + 1, int(np.pi / A7) + 2), np.inf); np.minimum.at(I, (a, e), r); return I
def cand(run, od):
    H = defaultdict(list); R = []
    for m in read(run, '/sins/tracker/tracks'):
        t = stamp_ns(m.header)
        for b in m.detections:
            p, z = b.bbox.center.position, b.bbox.size; h = H[b.id]; h.append((t / 1e9, p.x, p.y, float(b.results[0].hypothesis.score))); L, W = max(z.x, z.y), min(z.x, z.y); v = h[-1][3]
            if b.results[0].hypothesis.class_id != 'static' or len(b.results) > 1 or len(h) < 5 or v < .25: continue
            if not (abs(z.x - .5) >= .8 or abs(z.y - .5) >= .8 or abs(z.z - 1.7) >= 1.): continue
            w1 = [q for q in h if q[0] >= h[-1][0] - 1]; el = w1[-1][0] - w1[0][0]; n1 = np.hypot(w1[-1][1] - w1[0][1], w1[-1][2] - w1[0][2]); net = np.hypot(p.x - h[0][1], p.y - h[0][2]); sp = np.array([q[3] for q in h[-5:]])
            if net < max(.3, .5 * L) or el < .5 or n1 < .5 * v * el or sp.std() > .5 * sp.mean(): continue
            w3 = [q for q in h if q[0] >= h[-1][0] - 3]; T = [int(w3[0][0] * 1e9), t]; f = pd.DataFrame(dict(t_ns=T, x=[0., 0.], y=[0., 0.])); R.append(dict(t_ns=t, track_id=int(b.id.split('_')[-1]), x=p.x, y=p.y, z=p.z, bl=z.x, bw=z.y, h=z.z, yaw=yaw_from_quat(b.bbox.center.orientation), L=L, v=v, vx=b.results[0].pose.pose.position.x, vy=b.results[0].pose.pose.position.y, t3=w3[0][0], dx=p.x - w3[0][1], dy=p.y - w3[0][2], path=sum(np.hypot(i[1] - j[1], i[2] - j[2]) for i, j in zip(w3[1:], w3))))
    return pd.DataFrame(R)
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); z = C.odom_ground_z(c.odom); an = Ann(c); g = pd.read_csv(c.gt, keep_default_na=False); n = os.path.basename(D.rstrip('/')); B = []; T, M = read_odom(c.odom); Ts = T / 1e9; X = np.array([m[:3, 3] for m in M])
    for d in sorted(glob.glob(f'{D}/{w}_r[0-9]')):
        k = int(d[-1]); s = d + '/selected.json'; d += '_rerun' if os.path.exists(s) and json.load(open(s))['use'] == 'rerun' else ''; q = cand(f"{d}/{n if k == 1 else f'{n}r{k}'}_v2_coda{w if '_' in w else '0_' + w}", od)
        if len(q): B.append(q.assign(k=k))
    if not B: return pd.DataFrame()
    B = pd.concat(B, ignore_index=True); B['rng'] = C.robot_dist(B, od); B = B[(B.rng <= 20) & (B.rng >= 1.2) & (B.z - np.interp(B.t_ns / 1e9, z[:, 0], z[:, 1]) <= 2.5)].reset_index(drop=True); t = B.t_ns / 1e9
    rx = [np.interp(t, Ts, X[:, i]) - np.interp(B.t3, Ts, X[:, i]) for i in (0, 1)]; B['ego'] = np.hypot(B.dx - rx[0], B.dy - rx[1]) / B.L; B['net3'] = np.hypot(B.dx, B.dy) / B.L; B['straight'] = np.hypot(B.dx, B.dy) / B.path.clip(lower=1e-6); by = {a: b for a, b in B.groupby('t_ns')}; tk = np.array(sorted(by)); T_bv = np.array(json.load(open(c.gt[:-4] + '.json'))['T_base_velodyne']); H = []; F = {}
    for ts, q in scans(c.gt[:-7]):
        q = q[np.isfinite(q).all(1)]; q = q[np.linalg.norm(q, axis=1) > .8]; P = M[int(np.argmin(np.abs(T - ts)))] @ T_bv; H.append([ts, q, P, None]); H = H[-32:]
        if not len(tk) or np.abs(tk - ts).min() > 2e6: continue
        near = q[np.hypot(q[:, 0], q[:, 1]) < 26]; G = near @ P[:3, :3].T + P[:3, 3]
        for r in by[int(tk[np.argmin(np.abs(tk - ts))])].itertuples():
            cs, sn = np.cos(r.yaw), np.sin(r.yaw); dx, dy = G[:, 0] - r.x, G[:, 1] - r.y; u = G[(np.abs(cs * dx + sn * dy) <= r.bl / 2 + .05) & (np.abs(-sn * dx + cs * dy) <= r.bw / 2 + .05) & (np.abs(G[:, 2] - r.z) <= r.h / 2)]
            if len(u) < 5: continue
            lag = np.clip(r.L / r.v, .5, 3.); h = min(H, key=lambda h: abs((ts - h[0]) / 1e9 - lag))
            if abs((ts - h[0]) / 1e9 - lag) > .15: continue
            if h[3] is None: h[3] = image(h[1])
            p = (u - h[2][:3, 3]) @ h[2][:3, :3]; rr = np.linalg.norm(p, axis=1); I = h[3][((np.arctan2(p[:, 1], p[:, 0]) + np.pi) / A7).astype(int), ((np.arcsin(p[:, 2] / rr) + np.pi / 2) / A7).astype(int)]; m = np.maximum(.3, .02 * rr); F[r.Index] = (lag, len(u), np.isinf(I).mean(), (np.isfinite(I) & (I > rr + m)).mean(), (np.abs(I - rr) <= m).mean(), (I < rr - m).mean())
    B = B.join(pd.DataFrame.from_dict(F, orient='index', columns=['lag', 'n', 'unknown', 'free', 'occ', 'hidden'])); m = [an.near(*r) for r in B[['t_ns', 'x', 'y']].itertuples(index=False)]; B['d'] = [np.nan if i is None else i[0] for i in m]; B['near'] = ['' if i is None else i[1] for i in m]; B['obj'] = [-1 if i is None or i[2] is None else int(i[2]) for i in m]; B['fov'] = [i is not None and i[3] for i in m]; V = {int(i): v.sort_values('t_ns')[['t_ns', 'x', 'y']].astype(float).to_numpy() for i, v in g[g['class'] != ''].groupby('track_id')}
    def sp(a):
        if a.obj not in V: return np.nan
        q = V[a.obj]; f = lambda s, j: np.interp(a.t_ns + s * 5e8, q[:, 0], q[:, j]); return np.hypot(f(1, 1) - f(-1, 1), f(1, 2) - f(-1, 2))
    B['gtv'] = [sp(a) for a in B.itertuples()]; return B.assign(w=w)
if __name__ == '__main__':
    pd.set_option('display.width', 200); ws = sorted({os.path.basename(x).rsplit('_r', 1)[0] for x in glob.glob(D + '/*_r1')})
    with Pool(6) as P: A = pd.concat(P.map(one, ws, chunksize=1), ignore_index=True)
    A = A[A.d.notna()]; A['truth'] = np.where(A.d > 1, 'false', np.where(A.d > .5, 'edge', np.where(A.gtv > .3, 'mover', 'still agent'))); A.to_csv(OUT, index=False, float_format='%.3f'); K = A.k.nunique(); print('candidates per rep', (A.groupby('truth').size() / K).round(0).to_dict(), 'without answer', round(A.free.isna().mean(), 3)); V = A[A.free.notna()]
    print('\nmedians'); print(V.groupby('truth')[['L', 'h', 'v', 'net3', 'ego', 'straight', 'lag', 'n', 'unknown', 'free', 'occ', 'hidden']].median().round(2).to_string())
    for c, b in (('ego', [-1, .25, .5, .75, 1, 1.5, 99]), ('free', [-1, .1, .25, .5, .65, .8, .9, 1]), ('occ', [-1, .05, .1, .2, .35, .5, .8, 1])): print(f'\nrows per rep by {c}'); print((V.groupby([pd.cut(V[c], b), 'truth'], observed=False).size() / K).unstack().round(1).to_string())
    print('\nfree > 0.5 (half of the points): agents / tracks'); q = V[V.free > .5]; print(q.groupby('truth').agg(rows=('d', lambda s: round(len(s) / K, 1)), windows=('w', 'nunique'), tracks=('track_id', 'nunique'), objs=('obj', 'nunique')).to_string())
