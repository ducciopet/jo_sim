#!/usr/bin/env python3
"""What SINS already knew of the moving agents out of view that it calls static (28/12). Misses of e4 with a static track on the agent (as static_why.py), arm b of the replays with
points (replay_points.py). For each: the check that blocks it in the tracker's own log; was the agent in a camera view in the last 10 s (annotation); was it published dynamic / PD
(matched) in the last 10 s, by the same track or by another one; age of the track now on it.
usage (evaluation container): movers_history.py <PS2 json dir> <replays dir> <window,...> <out csv.gz>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, WS, OUT = sys.argv[1:5]; sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from harness.metrics import EvalConfig, evaluate, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(f'{D}/{w}/bag', topic='/b/obstacles')[0]; p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c)
    cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate); M = evaluate(gt, p, cfg); grid = make_grid(gt, cfg)
    L = pd.read_csv(f'{D}/{w}/b.csv', on_bad_lines='skip', low_memory=False); L = L[(L.confirmed == 1) & (L.matched == 1)]; by = {t: g for t, g in L.groupby('t')}; ts = np.array(sorted(by)); born = L.groupby('id').t.min(); pt = np.unique(pr.t_ns) / 1e9
    raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != '']; raw['f'] = raw.in_fov.astype(str) == 'True'; A = {(int(t), int(i)): (q, f) for t, i, q, f in zip(raw.t_ns, raw.track_id, raw['class'], raw.f)}; seen = {int(i): g[g.f].t_ns.to_numpy() / 1e9 for i, g in raw.groupby('track_id')}; first = (raw.groupby('track_id').t_ns.min() / 1e9).to_dict()
    o = pr[pr.l.notna()]; PB = {round(t / 1e9, 3): g[['x', 'y']].to_numpy() for t, g in o.groupby('t_ns')}; hist = {}; R = []; miss = 0
    for t, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
        P = gate(t, G, P); mg = {i for i, _, _ in _match(G, P, c.match_dist)[0]}; s = pt[max(np.searchsorted(pt, t + 1e-6, side='right') - 1, 0)]; T = by[ts[np.argmin(np.abs(ts - s))]]; f = int(fr[max(np.searchsorted(fr / 1e9, t + 1e-6, side='right') - 1, 0)]); pb = PB.get(round(s, 3))
        for i, g in enumerate(G):
            a = A.get((f, int(g[0])), ('?', False)); d = np.hypot(T.x - g[1], T.y - g[2])
            if i in mg:
                q = T[(d <= 1.) & ~T.status.isin(['static', 'suppressed'])]
                if len(q): r = q.loc[d[q.index].idxmin()]; hist.setdefault(int(g[0]), []).append((t, int(r.id), r.status, r.cls))
                continue
            if g[3] != 'dynamic': continue
            miss += not a[1]
            if a[1] or pb is not None and (np.hypot(pb[:, 0] - g[1], pb[:, 1] - g[2]) <= 1.).any(): continue
            q = T[(d <= np.maximum(.5, T[['sx', 'sy']].max(axis=1) / 2)) & T.status.isin(['static', 'suppressed'])]
            if q.empty: continue
            r = q.loc[d[q.index].idxmin()]; why = 'slow' if not r.speed_ok else 'birth spot' if not r.left_ok else 'consistency' if not r.cons_ok else 'point veto' if 0 <= r.pm_frac < .5 else 'unsteady' if not r.motion_ev else 'disocclusion' if r.disocc else 'size gate' if not r.size_ok and r.dyn_ticks >= r.confirm_ticks else 'waiting'
            h = [x for x in hist.get(int(g[0]), []) if t - x[0] <= 10]; v = seen[int(g[0])]; v = v[(v < t) & (v > t - 10)]
            R.append(dict(w=w, t=t, id=int(g[0]), cls=a[0], trk=int(r.id), why=why, age=t - born[r.id], since_view=t - v.max() if len(v) else np.nan, since_ok=t - h[-1][0] if h else np.nan, same=bool(h) and h[-1][1] == r.id, was=h[-1][2] if h else '', don=h[-1][1] if h else -1, gx=g[1], gy=g[2], had_cls=any(x[3] != '-' for x in h), annotated=t - first[int(g[0])], L=max(r.sx, r.sy), v=r.speed))
    return R, dict(w=w, fn=M.fn, num=M.num_gt, out_miss=miss)
if __name__ == '__main__':
    with Pool(9) as P: r = P.map(one, WS.split(','), chunksize=1)
    A = pd.DataFrame(sum((x[0] for x in r), [])); S = pd.DataFrame([x[1] for x in r]); N = S.num.sum(); A.to_csv(OUT, index=False, float_format='%.3f'); pts = lambda n: f'{n} ({100 * n / N:.2f})'
    print(f'agent frames {N}, missed movers out of view {S.out_miss.sum()}, of which with a static track on them {pts(len(A))} (MOTA points in brackets)')
    A['ok'] = np.where(A.since_ok.isna(), 'never in the last 10 s', np.where(A.same, 'yes, same track', 'yes, another track')); A['view'] = np.where(A.since_view.isna(), 'not seen by a camera', 'in a camera view'); B = A.groupby(['why', 'ok']).size().unstack(fill_value=0); B['all'] = B.sum(axis=1); print('\npublished as an agent before, by check that blocks now'); print(B.sort_values('all', ascending=False).to_string())
    print('\n', A.groupby(['ok', 'view']).size().unstack(fill_value=0).assign(all=lambda d: d.sum(axis=1)).to_string())
    X = A[A.ok == 'yes, another track']; print('\nanother track: since it was last right, s', pd.cut(X.since_ok, [0, .5, 1, 2, 5, 10]).value_counts(sort=False).to_dict(), 'agents', X.groupby(['w', 'id']).ngroups); print('age of the static track on the agent, s:', {k: g.age.quantile([.25, .5, .75]).round(1).tolist() for k, g in A.groupby('ok')}); print('annotated for less than 1 s:', pts(int((A.annotated < 1).sum()))); print('per window', A.groupby(['w', 'ok']).size().unstack(fill_value=0).to_string())
