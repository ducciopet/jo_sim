#!/usr/bin/env python3
"""How much each vehicle defect weighs with coda_v19pb (28/12, e4, tracker-only replays of movers_27dec, arm b, published boxes; the tracks from the tracker's own csv).
Every scored row of an annotated vehicle: found / missed (moving or still, in a camera view or not, why); every false box: on an annotated vehicle (inside its box + 0.5 m) or not; ID switches of vehicles.
Vehicles that start: moving rows out of view up to 5 s after the vehicle was last still. Parked vehicles out of view are NOT scored by e4: counted apart (seen by a camera before, still, within range).
Tracks: scans in which a vehicle carries 2 or more matched tracks (centre inside its box + 0.3 m), and for how long in a row.
usage (evaluation container): vehicle_weight.py <PS2 json dir> <replays dir> <window,...> <out csv prefix>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, WS, OUT = sys.argv[1:5]; sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from harness.metrics import EvalConfig, evaluate, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry
SMALL = ('Pedestrian', 'Bike', 'Scooter', 'Horse', 'Skateboard')
def inside(b, x, y, m):
    c, s = np.cos(b.yaw), np.sin(b.yaw); dx, dy = x - b.x, y - b.y; return (np.abs(c * dx + s * dy) <= b.l / 2 + m) & (np.abs(-s * dx + c * dy) <= b.w / 2 + m)
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(f'{D}/{w}/bag', topic='/b/obstacles')[0]; p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c)
    cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate); M = evaluate(gt, p, cfg); grid = make_grid(gt, cfg)
    raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[(raw['class'] != '') & ~raw['class'].isin(SMALL)]; raw = raw.astype({q: float for q in 'x y l w yaw npts'.split()}); raw['f'] = raw.in_fov.astype(str) == 'True'
    A = dict(list(raw.groupby('t_ns'))); vid = set(raw.track_id.astype(int)); g2, _ = C.gt_tracks({int(i): g.sort_values('t_ns')[['t_ns', 'x', 'y', 'z', 'yaw']].to_numpy(float) * [1e-9, 1, 1, 1, 1] for i, g in raw.groupby('track_id')}, dyn_speed=c.dyn_speed) if vid else (None, None); st = {}
    if vid:
        names = sorted(vid)
        for i, g in g2.groupby('track_id'): st[names[i]] = (g.t_ns.to_numpy() / 1e9, (g.state == 'dynamic').to_numpy())
    pt = np.unique(pr.t_ns) / 1e9; rows, fps, last, sw = [], [], {}, 0
    for t, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
        P = gate(t, G, P); m = _match(G, P, c.match_dist)[0]; mg = {i: j for i, j, _ in m}; up = {j for _, j, _ in m}; f = int(fr[max(np.searchsorted(fr / 1e9, t + 1e-6, side='right') - 1, 0)]); V = A.get(f)
        o = [] if V is None else list(V.itertuples())
        for i, g in enumerate(G):
            if int(g[0]) not in vid: continue
            b = next((b for b in o if int(b.track_id) == int(g[0])), None)
            if b is None: continue
            on = [j for j, q in enumerate(P) if inside(b, q[1], q[2], .5)]; T, Y = st.get(int(g[0]), (np.zeros(0), np.zeros(0, bool))); s = T[(~Y) & (T < t - 1e-3)]; since = t - s.max() if len(s) else np.nan
            if i in mg:
                q = int(P[mg[i]][0]); sw += int(g[0]) in last and last[int(g[0])] != q; new = int(g[0]) in last and last[int(g[0])] != q; last[int(g[0])] = q
            rows.append(dict(w=w, t=t, id=int(g[0]), cls=b._asdict().get('_3', ''), moving=g[3] == 'dynamic', fov=b.f, found=i in mg, boxes=len(on), extra=sum(j not in up for j in on), since_still=since, switch=bool(i in mg and new), npts=b.npts))
        for j, q in enumerate(P):
            if j not in up: k = [b for b in o if inside(b, q[1], q[2], .5)]; fps.append(dict(w=w, t=t, on=int(k[0].track_id) if k else -1, scored=bool(k) and any(int(g[0]) == int(k[0].track_id) for g in G)))
    # tracks on each vehicle, and parked vehicles out of view (not scored)
    L = pd.read_csv(f'{D}/{w}/b.csv', on_bad_lines='skip', low_memory=False); L = L[(L.confirmed == 1) & (L.matched == 1)]; by = dict(list(L.groupby('t'))); ts = np.array(sorted(by)); PB = {t: g for t, g in pr[pr.l.notna()].groupby('t_ns')}; pk = np.array(sorted(PB)); trk = []; seen = {}
    for f in sorted(A):
        r = C.robot_dist(A[f], od); T = by[ts[np.argmin(np.abs(ts - f / 1e9))]]; P = PB[pk[np.argmin(np.abs(pk - f))]]
        for b, d in zip(A[f].itertuples(), np.asarray(r)):
            i = int(b.track_id); seen[i] = seen.get(i, False) or b.f; X, Y = st.get(i, (np.zeros(0), np.zeros(0, bool)))
            if d > c.range or not len(X) or b.npts < c.min_pts: continue
            q = T[inside(b, T.x, T.y, .3)]; pub = P[inside(b, P.x, P.y, .5)]; trk.append(dict(w=w, t=f / 1e9, id=i, moving=bool(Y[np.argmin(np.abs(X - f / 1e9))]), fov=b.f, seen=seen[i], tracks=len(q), ids=' '.join(map(str, sorted(q.id))), dyn=int((q.status == 'dynamic').sum()), pub=len(pub)))
    return rows, fps, trk, dict(w=w, fp=M.fp, fn=M.fn, idsw=M.idsw, num=M.num_gt, sw=sw)
if __name__ == '__main__':
    with Pool(9) as P: r = P.map(one, WS.split(','), chunksize=1)
    pd.set_option('display.width', 220); R, F, T = (pd.DataFrame(sum((x[k] for x in r), [])) for k in range(3)); Z = pd.DataFrame([x[3] for x in r]); R.to_csv(OUT + '_rows.csv.gz', index=False, float_format='%.3f'); T.to_csv(OUT + '_tracks.csv.gz', index=False, float_format='%.3f')
    N = Z.num.sum(); pts = lambda n: f'{int(n)} ({100 * n / N:.2f})'; print(f'all errors {Z.fp.sum() + Z.fn.sum() + Z.idsw.sum()} of {N} rows (points in brackets); FP {Z.fp.sum()} FN {Z.fn.sum()} IDSW {Z.idsw.sum()}')
    mi = R[~R.found]; print(f'vehicle rows scored {len(R)} ({R.groupby(["w", "id"]).ngroups} vehicles), missed {pts(len(mi))}, false boxes on a vehicle {pts((F.on >= 0).sum())} (of a scored one {pts(F.scored.sum())}), ID switches of vehicles {pts(R.switch.sum())}')
    mi = mi.assign(kind=np.where(~mi.moving, np.where(mi.boxes > 0, 'still, a box on it but off centre', 'still, nothing on it'), np.where(~mi.fov & (mi.since_still <= 5), 'STARTED out of view (<= 5 s ago)', np.where(mi.fov, 'moving in view', 'moving out of view'))), box=np.where(mi.boxes > 0, 'box on it', 'none')); print(mi.groupby(['kind', 'box']).size().unstack(fill_value=0).to_string())
    print('\nfalse boxes of scored vehicles, moving / still x in view:', R.groupby(['moving', 'fov']).extra.sum().to_dict(), '; rows with 2+ published boxes', pts((R.boxes > 1).sum()))
    print('per vehicle, errors'); q = R.assign(miss=~R.found).groupby(['w', 'id', 'moving']).agg(rows=('t', 'size'), miss=('miss', 'sum'), extra=('extra', 'sum'), switch=('switch', 'sum')); q['err'] = q.miss + q.extra + q.switch; print(q.sort_values('err', ascending=False).head(16).to_string())
    O = T[~T.moving & ~T.fov & T.seen]; print(f'\nPARKED, out of view, seen before (not scored by e4): {len(O)} rows, {O.groupby(["w", "id"]).ngroups} vehicles, published {O["pub"].gt(0).mean():.0%}, a track on it {O.tracks.gt(0).mean():.0%}')
    print('\nTRACKS per vehicle scan'); print(T.groupby(['moving', 'fov']).agg(rows=('t', 'size'), none=('tracks', lambda x: (x == 0).mean()), two_plus=('tracks', lambda x: (x > 1).mean()), pub_two=('pub', lambda x: (x > 1).mean())).round(3).to_string())
    run = []
    for _, g in T[T.tracks > 1].groupby(['w', 'id']): run += (g.groupby((g.t.diff() > .25).cumsum()).t.agg(lambda x: x.max() - x.min() + .1)).tolist()
    run = np.array(run); print(f'stretches with 2+ tracks: {len(run)}, length s median {np.median(run) if len(run) else 0:.1f} p90 {np.quantile(run, .9) if len(run) else 0:.1f} max {run.max() if len(run) else 0:.1f}')
