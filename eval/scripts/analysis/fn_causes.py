#!/usr/bin/env python3
"""One cause for every missed agent of the e4 score (24/12), recorded runs, counts equal the score. First that applies, along the chain (boxes grown by 0.3 m):
  shared     a published box holds the agent's centre or lies within 1 m (its match went to another agent, or the box is off)
  static     no published box, but a track called static holds the centre or is within 0.5 m: seen, label not given
  untracked  a detection box holds the centre or is within 0.5 m, no track published by the tracker there (new or suppressed)
  few points no detection, the annotated box holds < 10 LiDAR points
  no box     no detection, >= 10 points
usage (evaluation container): fn_causes.py <PS2 json dir> <arm dir> <out csv.gz>"""
import argparse, glob, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, OUT = sys.argv[1:4]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from vehicle_box_live2 import read
from harness.metrics import EvalConfig, evaluate, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry, stamp_ns, yaw_from_quat
def grab(run, topic): return {stamp_ns(m.header): np.array([(q.bbox.center.position.x, q.bbox.center.position.y, q.bbox.size.x, q.bbox.size.y, yaw_from_quat(q.bbox.center.orientation), bool(q.results) and q.results[0].hypothesis.class_id == 'static') for q in m.detections], float).reshape(-1, 6) for m in read(run, topic)}
def on(B, x, y, r):
    if B is None or not len(B): return np.zeros(0, bool)
    dx, dy = x - B[:, 0], y - B[:, 1]; c, s = np.cos(B[:, 4]), np.sin(B[:, 4]); return (np.hypot(dx, dy) <= r) | ((np.abs(c * dx + s * dy) <= B[:, 2] / 2 + .3) & (np.abs(-s * dx + c * dy) <= B[:, 3] / 2 + .3))
def one(q):
    w, k = q; c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); n = os.path.basename(D.rstrip('/')); d = f'{D}/{w}_r{k}'; s = d + '/selected.json'; d += '_rerun' if os.path.exists(s) and json.load(open(s))['use'] == 'rerun' else ''; run = f"{d}/{n if k == 1 else f'{n}r{k}'}_v2_coda{w if '_' in w else '0_' + w}"
    od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(run)[0]; p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c); cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate); M = evaluate(gt, p, cfg); grid = make_grid(gt, cfg)
    raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != '']; A = {(int(t), int(i)): (q, str(f) == 'True', int(float(m)), float(r), float(l), float(ww), float(h)) for t, i, q, f, m, r, l, ww, h in zip(raw.t_ns, raw.track_id, raw['class'], raw.in_fov, raw.npts, raw.range, raw.l, raw.w, raw.h)}
    TR, DE = grab(run, '/sins/tracker/tracks'), grab(run, '/sins/dbscan_detector/fused/detections3d'); o = pr[pr.l.notna()]; PB = {int(t): g[['x', 'y', 'l', 'w', 'yaw']].assign(s=0).to_numpy(float) for t, g in o.groupby('t_ns')}; at = {n_: np.array(sorted(x)) for n_, x in (('t', TR), ('d', DE))}; pt = np.unique(pr.t_ns)
    pick = lambda ts, t: int(ts[max(np.searchsorted(ts / 1e9, t + 1e-6, side='right') - 1, 0)]); first = {}; R = []; tot = {}; hit = {}
    for t, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
        P = gate(t, G, P); mg = {i for i, _, _ in _match(G, P, c.match_dist)[0]}; f = pick(fr, t)
        for i, g in enumerate(G):
            first.setdefault(g[0], t); a = A.get((f, int(g[0])), ('?', False, -1, np.nan, 0, 0, 0)); tot[g[3], a[1]] = tot.get((g[3], a[1]), 0) + 1
            if i in mg: continue
            x, y = g[1:3]; T, X, B = TR[pick(at['t'], t)], DE[pick(at['d'], t)], PB.get(pick(pt, t)); h = on(T, x, y, .5); dt = on(X, x, y, .5); big = [X[j, 2] * X[j, 3] for j in np.flatnonzero(dt)]; nn = min([np.hypot(x - u[1], y - u[2]) for u in G if u[0] != g[0]] + [99.])
            cause = 'shared' if on(B, x, y, 1.).any() else 'static' if len(T) and (h & (T[:, 5] > 0)).any() else 'untracked' if dt.any() else 'few points' if a[2] < 10 else 'no box'
            R.append(dict(w=w, k=k, t=round(t - grid[0], 1), id=int(g[0]), state=g[3], cls=a[0], fov=a[1], npts=a[2], rng=a[3], h=a[6], since=round(t - first[g[0]], 1), cause=cause, area=min(big) if big else np.nan, gtarea=a[4] * a[5], nn=nn))
    assert len(R) == M.fn, (q, len(R), M.fn); return R, [dict(w=w, k=k, state=s, fov=f, n=n) for (s, f), n in tot.items()]
if __name__ == '__main__':
    pd.set_option('display.width', 220); pd.set_option('display.max_rows', 200)
    q = sorted({(os.path.basename(x).rsplit('_r', 1)[0], int(x[-1])) for x in glob.glob(D + '/*_r[0-9]')})
    with Pool(12) as P: r = P.map(one, q, chunksize=1)
    A = pd.DataFrame(sum((x[0] for x in r), [])); T = pd.DataFrame(sum((x[1] for x in r), [])); A.to_csv(OUT, index=False, float_format='%.3f'); K = T.k.nunique(); N = T.n.sum() / K
    A['who'] = A.cls.map({'Pedestrian': 'pedestrian', 'Bike': 'bike/scooter', 'Scooter': 'bike/scooter'}).fillna('vehicle/other'); A['view'] = np.where(A.fov, 'in view', 'out of view'); T['view'] = np.where(T.fov, 'in view', 'out of view'); tot = T.groupby(['state', 'view']).n.sum() / K
    print(f'runs {len(q)}, per rep: agent frames {N:.0f}, missed {len(A) / K:.0f} = {100 * len(A) / K / N:.1f}% (each 1% = 1 MOTA point at most)')
    x = (A.groupby(['state', 'view', 'cause']).size() / K).unstack(fill_value=0); x['all'] = x.sum(axis=1); x['of'] = tot; x['missed%'] = 100 * x['all'] / x.of; print('\nmissed per rep, state x view x cause'); print(x.round(1).to_string())
    print('\nin MOTA points'); print((100 * A.groupby(['state', 'view', 'cause']).size() / K / N).unstack(fill_value=0).round(1).to_string())
    print('\nstate x who x cause'); print((A.groupby(['state', 'who', 'cause']).size() / K).unstack(fill_value=0).round(0).to_string())
    d = A[A.state == 'dynamic']; print('\nmoving: cause x time since first scored [s]'); print((d.groupby(['cause', pd.cut(d.since, [-1, .5, 1, 2, 5, 99])], observed=False).size() / K).unstack().round(0).to_string()); print('\nmoving: cause x range [m]'); print((d.groupby(['cause', pd.cut(d.rng, [0, 5, 10, 15, 20, 26])], observed=False).size() / K).unstack().round(0).to_string()); print('\nmoving: cause x LiDAR points'); print((d.groupby(['cause', pd.cut(d.npts, [-2, 4, 9, 19, 49, 199, 1e9])], observed=False).size() / K).unstack().round(0).to_string())
    g = A.groupby(['w', 'id']).size() / K; g = g.sort_values(ascending=False); print(f'\nconcentration: {len(g)} agents missed at least once; the worst 10 hold {100 * g.head(10).sum() / g.sum():.0f}%, 30 {100 * g.head(30).sum() / g.sum():.0f}%')
