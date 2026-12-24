#!/usr/bin/env python3
"""Offline estimate on e4 (23/12) of the rule "a DYNAMIC label is dropped when the box says it left its place in the last second (speed x 1 s > its longest side) but >= 80% of its
points were already occupied in the scan 1 s earlier" (occupied_before.py): unclassified -> not published, classified -> potentially dynamic. Output only.
CLOUD=vox (environment, 24/12): the points preprocessing_node really has before the wall strip (+-25 m, voxel centroids 0.075 / 0.045 m, > 0.15 m above a flat ground) instead of the full scan.
usage (evaluation container): [CLOUD=vox] occupied_rule.py <PS2 json dir> <out csv> <arm dir> [<arm dir>...]"""
import argparse, glob, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, OUT, *D = sys.argv[1:]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis'), str(J / 'eval/diagnostics/free_space')]
import numpy as np, pandas as pd
import coda_eval as C
from scipy.spatial import cKDTree
from multiprocessing import Pool
from first_vote import Ann, W
from free_space_probe import read_odom, scans
from harness.ros_io import load_obstacles, load_odometry, load_track_classes
from harness.metrics import EvalConfig, evaluate
from harness.tracks import EMPTY_FRAME_ID, make_tracks
VOX = os.environ.get('CLOUD') == 'vox'
def vox(q):
    q = q[(np.abs(q[:, :2]) <= 25).all(1)]; n = np.linalg.norm(q, axis=1) < 8.; O = []
    for a, s in ((q[n], .075), (q[~n], .045)):
        _, i, c = np.unique(np.floor(a / s).astype(np.int64) @ np.array([1 << 42, 1 << 21, 1]), return_inverse=True, return_counts=True); O.append(np.stack([np.bincount(i.ravel(), a[:, k]) / c for k in range(3)], 1))
    return np.concatenate(O)
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); L = []
    for a in D:
        for d in sorted(glob.glob(f'{a}/{w}_r[0-9]')):
            n = os.path.basename(a.rstrip('/')); k = d[-1]; s = d + '/selected.json'; d += '_rerun' if os.path.exists(s) and json.load(open(s))['use'] == 'rerun' else ''; run = f"{d}/{n if k == '1' else n + 'r' + k}_v2_coda{w if '_' in w else '0_' + w}"; p = load_obstacles(run)[0]; cl = load_track_classes(run); o = C.objects(p).copy(); o['c'] = [cl.get((int(t), int(i)), '') for t, i in zip(o.t_ns, o.track_id)]; o['rng'] = C.robot_dist(o, od); o['hit'] = False; L.append((n, int(k), p, o))
    by = {}
    for j, (_, _, _, o) in enumerate(L):
        for r in o[(o.state == 'dynamic') & (np.hypot(o.vx, o.vy) > o[['l', 'w']].max(axis=1)) & (o.rng <= 25)].itertuples(): by.setdefault(int(r.t_ns), []).append((j, r))
    T_bv = np.array(json.load(open(c.gt[:-4] + '.json'))['T_base_velodyne']); T, M = read_odom(c.odom); H = []; tk = np.array(sorted(by))
    for t, q in scans(c.gt[:-7]):
        i = int(np.argmin(np.abs(T - t))); q = q[np.isfinite(q).all(1)]; q = vox(q) if VOX else q[np.hypot(q[:, 0], q[:, 1]) < 28]; X = M[i] @ T_bv; P = q @ X[:3, :3].T + X[:3, 3]; P = P[(P[:, 2] > np.interp(t / 1e9, z[:, 0], z[:, 1]) + .15) & (P[:, 2] < np.interp(t / 1e9, z[:, 0], z[:, 1]) + 3)] if VOX else P; H.append([t, P, None]); H = H[-12:]
        if not len(tk) or np.abs(tk - t).min() > 2e6: continue
        h = min(H, key=lambda h: abs((t - h[0]) / 1e9 - 1.))
        if abs((t - h[0]) / 1e9 - 1.) > .06: continue
        for j, r in by[int(tk[np.argmin(np.abs(tk - t))])]:
            u = P[(np.abs(P[:, 0] - r.x) < 8) & (np.abs(P[:, 1] - r.y) < 8)]; cs, sn = np.cos(r.yaw), np.sin(r.yaw); dx, dy = u[:, 0] - r.x, u[:, 1] - r.y; u = u[(np.abs(cs * dx + sn * dy) <= r.l / 2 + .05) & (np.abs(-sn * dx + cs * dy) <= r.w / 2 + .05) & (np.abs(u[:, 2] - r.z) <= r.h / 2)]
            if len(u) < 5: continue
            if h[2] is None: h[2] = cKDTree(h[1])
            if np.isfinite(h[2].query(u[:: max(1, len(u) // 200)], distance_upper_bound=max(.15, .02 * r.rng))[0]).mean() >= .8: L[j][3].at[r.Index, 'hit'] = True
    R = []
    for n, k, p, o in L:
        q = o.copy(); q.loc[q.hit & (q.c != ''), 'state'] = 'potentially_dynamic'; q = q[~(q.hit & (q.c == ''))].drop(columns=['c', 'rng', 'hit']); q = make_tracks(q.to_dict('records') + [dict(t_ns=int(t), track_id=EMPTY_FRAME_ID) for t in np.setdiff1d(p.t_ns.unique(), q.t_ns.unique())]); r = dict(arm=n, w=w, k=k, hits=int(o.hit.sum()))
        for m, x in (('off', p), ('on', q)):
            y, g, _ = C.joint_ignore(x, ign, fr, od, z, c); S = evaluate(gt, y, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g)).to_dict(); r.update({f'{m}_{e}': S[e] for e in ('fp', 'fn', 'idsw')}, num_gt=S['num_gt'])
        R.append(r)
    return R
if __name__ == '__main__':
    ws = sorted({os.path.basename(x).rsplit('_r', 1)[0] for a in D for x in glob.glob(a + '/*_r1')})
    with Pool(7) as P: A = pd.DataFrame(sum(P.map(one, ws, chunksize=1), []))
    A.to_csv(OUT, index=False); [A.__setitem__(n, A[f'{n}_fp'] + A[f'{n}_fn'] + A[f'{n}_idsw']) for n in ('off', 'on')]; A['x'] = A.on - A.off
    for a, g in A.groupby('arm'):
        s = g.sum(numeric_only=True); print(f"\n{a}: runs {len(g)} MOTA {100 * (1 - s.off / s.num_gt):.2f} -> {100 * (1 - s.on / s.num_gt):.2f}  FP {s.off_fp:.0f} -> {s.on_fp:.0f} FN {s.off_fn:.0f} -> {s.on_fn:.0f} IDSW {s.off_idsw:.0f} -> {s.on_idsw:.0f}  better {(g.x < 0).sum()} worse {(g.x > 0).sum()} equal {(g.x == 0).sum()}  labels dropped {s.hits:.0f}")
        if 'new' not in E: print(g.pivot_table(index='w', columns='k', values='x').to_string())
