#!/usr/bin/env python3
"""The same PS2 results (e4, CODa dev, 5 reps) read per OBJECT and per box, not per scan (23/12). The scored FN/FP counts are per grid frame (10 Hz).
objects.csv: one row per scored GT object, state and rep: scored frames, matched frames, frames where the centre is unmatched but lies inside
  (+0.3 m) a published box ('covered': seen, but in a box shared with a neighbour or off centre).
vehicles.csv: one row per rep, annotated vehicle and frame within range: published boxes whose centre is on its footprint (+0.5 m).
fp.csv: every FP, whether its centre is on an annotated vehicle footprint (+0.5 m; ignored rows included). Counts checked against the JSONs."""
import argparse, json, os, sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval')]
import coda_eval as C
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry
W = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); O = Path('eval/results/dev/object_view_23dec')
SMALL = ('Pedestrian', 'Bike', 'Scooter', 'Horse', 'Skateboard')
def inside(px, py, x, y, l, w, yaw, m):
    dx, dy = px - x, py - y; c, s = np.cos(yaw), np.sin(yaw); return (abs(c * dx + s * dy) <= l / 2 + m) & (abs(-s * dx + c * dy) <= w / 2 + m)
def one(job):
    w, k = job; d = json.load(open(f"eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2{'' if k == 1 else 'r' + str(k)}_{w}.json")); c = argparse.Namespace(**d['config'])
    od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(c.run, c.topic)[0]; p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c)
    cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False); grid = make_grid(gt, cfg)
    raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != ''].astype({q: float for q in 'x y l w h yaw npts'.split()}); raw['track_id'] = raw.track_id.astype(int)
    cls = raw.groupby('track_id')['class'].first().to_dict(); by = {t: g for t, g in raw.groupby('t_ns')}; ob = p[p.l.notna()]; pb = {t: g for t, g in ob.groupby('t_ns')}; st = np.unique(p.t_ns.to_numpy())
    A = {}; V = []; F = []; nfn = nfp = 0
    for tt, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
        s = int(st[max(np.searchsorted(st / 1e9, tt + 1e-6, side='right') - 1, 0)]); B = pb.get(s); P0 = P; P = gate(tt, G, P); m = _match(G, P, c.match_dist)[0]; mg = {i for i, _, _ in m}; mp = {j for _, j, _ in m}
        f = int(fr[np.argmin(abs(fr / 1e9 - tt))]); R = by.get(f); veh = R[~R['class'].isin(SMALL)] if R is not None else None

        for i, g in enumerate(G):
            a = A.setdefault((int(g[0]), g[3]), [0, 0, 0]); a[0] += 1; a[1] += i in mg
            if i not in mg:
                nfn += 1; a[2] += B is not None and bool(inside(g[1], g[2], B.x.to_numpy(), B.y.to_numpy(), B.l.to_numpy(), B.w.to_numpy(), B.yaw.to_numpy(), .3).any())
        if veh is not None:
            q = np.array([[z[1], z[2]] for z in P0]).reshape(-1, 2)
            rd = C.robot_dist(veh, od) if len(veh) else []
            for z, dz in zip(veh.itertuples(), rd):
                if dz <= c.range: V.append((w, k, round(tt - grid[0], 1), z.track_id, z[raw.columns.get_loc('class') + 1], round(z.l, 1), int(z.npts), str(z.in_fov), int(inside(q[:, 0], q[:, 1], z.x, z.y, z.l, z.w, z.yaw, .5).sum())))
        for j, q in enumerate(P):
            if j in mp: continue
            nfp += 1; on = veh is not None and len(veh) and bool(inside(q[1], q[2], veh.x.to_numpy(), veh.y.to_numpy(), veh.l.to_numpy(), veh.w.to_numpy(), veh.yaw.to_numpy(), .5).any()); F.append((w, k, round(tt - grid[0], 1), int(q[0]), round(q[1], 2), round(q[2], 2), q[3], bool(on)))
    M = d['metrics']['full']; assert (nfn, nfp) == (M['fn'], M['fp']), (job, nfn, nfp, M['fn'], M['fp'])
    return [(w, k, i, cls[i], s, *a) for (i, s), a in A.items()], V, F
if __name__ == '__main__':
    with Pool(12) as pool: R = pool.map(one, [(w, k) for w in W for k in range(1, 6)], chunksize=1)
    O.mkdir(parents=True, exist_ok=True); pd.set_option('display.width', 200); pd.set_option('display.max_rows', 300)
    A = pd.DataFrame([x for r in R for x in r[0]], columns='w k id cls state n hit covered'.split()); V = pd.DataFrame([x for r in R for x in r[1]], columns='w k t id cls l npts in_fov boxes'.split()); F = pd.DataFrame([x for r in R for x in r[2]], columns='w k t id x y state on_vehicle'.split())
    A.to_csv(O / 'objects.csv', index=False); V.to_csv(O / 'vehicles.csv.gz', index=False); F.to_csv(O / 'fp.csv.gz', index=False)
    B = A.groupby(['w', 'id', 'cls', 'state'])[['n', 'hit', 'covered']].sum() / 5; B['rec'] = B.hit / B.n; B['rec_cov'] = (B.hit + B.covered) / B.n; B = B[B.n >= 5].reset_index()
    B['bin'] = pd.cut(B.rec, [-.01, .001, .25, .5, .8, 1.01], labels=['never', '<25%', '25-50%', '50-80%', '>80%']); B['g'] = B.cls.where(B.cls.isin(['Pedestrian', 'Bike', 'Scooter']), 'vehicle/other')
    print('objects (>= 0.5 s scored) by share of frames found\n', B.groupby(['state', 'g', 'bin'], observed=False).size().unstack().to_string()); print('\nstill objects\n', B[B.state != 'dynamic'].sort_values('n', ascending=False).round(2).to_string())
    print('\nframes', B.groupby('state')[['n', 'hit', 'covered']].sum().round(0).to_string())
    V['big'] = V.l > 3; print('\nvehicle frames (per rep) by boxes on the footprint\n', (V[V.big].assign(b=V.boxes.clip(upper=4)).groupby(['cls', 'b']).size().unstack(fill_value=0) / 5).round(0).to_string()); print((V[V.big].assign(b=V.boxes.clip(upper=4)).groupby(['w', 'b']).size().unstack(fill_value=0) / 5).round(0).to_string())
    print('\nFP per rep on an annotated vehicle', (F.groupby(['w', 'on_vehicle']).size().unstack(fill_value=0) / 5).round(0).to_string(), len(F) / 5, F.on_vehicle.sum() / 5)
