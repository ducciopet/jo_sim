#!/usr/bin/env python3
"""Why a moving agent that SINS tracks is called static (24/12): the tracker's own log (track_debug_csv) on tracker-only replays, not a reconstruction. For every miss of e4 with a
static track on the agent (as in fn_causes.py), the first condition that fails on that tick, in the tracker's order:
  slow (speed), birth spot (net_footprints), consistency, point veto, unsteady (KF confidence, no point vote), disocclusion, size gate, waiting (all passed, ticks < confirm ticks).
Limit: fused/clusters is not in the recordings, so the point vote and veto abstain here. usage (evaluation container): static_why.py <PS2 json dir> <replays dir> <window,...>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, WS = sys.argv[1:4]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from harness.metrics import EvalConfig, evaluate, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(f'{D}/{w}/bag')[0]; p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c); cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate); M = evaluate(gt, p, cfg); grid = make_grid(gt, cfg)
    L = pd.read_csv(f'{D}/{w}/dbg.csv', on_bad_lines='skip', low_memory=False); L = L[(L.confirmed == 1) & (L.matched == 1)]; by = {t: g for t, g in L.groupby('t')}; ts = np.array(sorted(by)); pt = np.unique(pr.t_ns) / 1e9; raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != '']; A = {(int(t), int(i)): (q, str(f) == 'True') for t, i, q, f in zip(raw.t_ns, raw.track_id, raw['class'], raw.in_fov)}; o = pr[pr.l.notna()]; PB = {round(t / 1e9, 3): g[['x', 'y']].to_numpy() for t, g in o.groupby('t_ns')}; R = []
    for t, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
        P = gate(t, G, P); mg = {i for i, _, _ in _match(G, P, c.match_dist)[0]}; s = pt[max(np.searchsorted(pt, t + 1e-6, side='right') - 1, 0)]; tk = ts[np.argmin(np.abs(ts - s))]; f = int(fr[max(np.searchsorted(fr / 1e9, t + 1e-6, side='right') - 1, 0)]); T = by[tk]; pb = PB.get(round(s, 3))
        for i, g in enumerate(G):
            if i in mg or g[3] != 'dynamic': continue
            if pb is not None and (np.hypot(pb[:, 0] - g[1], pb[:, 1] - g[2]) <= 1.).any(): continue
            d = np.hypot(T.x - g[1], T.y - g[2]); q = T[(d <= np.maximum(.5, T[['sx', 'sy']].max(axis=1) / 2)) & T.status.isin(['static', 'suppressed'])]
            if q.empty: continue
            r = q.loc[d[q.index].idxmin()]; why = 'slow' if not r.speed_ok else 'birth spot' if not r.left_ok else 'consistency' if not r.cons_ok else 'point veto' if r.pm_frac >= 0 and r.pm_frac < .5 else 'unsteady' if not r.motion_ev else 'disocclusion' if r.disocc else 'size gate' if not r.size_ok and r.dyn_ticks >= r.confirm_ticks else 'waiting'
            a = A.get((f, int(g[0])), ('?', False)); R.append(dict(w=w, t=t, id=int(g[0]), cls=a[0], fov=a[1], trk=int(r.id), why=why, size_ok=r.size_ok, dyn=r.dyn_ticks, conf=r.confirm_ticks, hits=r.hits, speed=r.speed, L=max(r.sx, r.sy), W=min(r.sx, r.sy), h=r.sz))
    return R, dict(w=w, mota=100 * M.mota, fn=M.fn, num=M.num_gt)
if __name__ == '__main__':
    pd.set_option('display.width', 200)
    with Pool(9) as P: r = P.map(one, WS.split(','), chunksize=1)
    A = pd.DataFrame(sum((x[0] for x in r), [])); S = pd.DataFrame([x[1] for x in r]); print(S.round(1).to_string(index=False)); N = S.num.sum(); A['who'] = A.cls.map({'Pedestrian': 'pedestrian', 'Bike': 'bike/scooter', 'Scooter': 'bike/scooter'}).fillna('vehicle/other'); A['view'] = np.where(A.fov, 'in view', 'out of view')
    print(f'\nmoving agents called static: {len(A)} frames = {100 * len(A) / N:.1f}% of {N}'); x = A.groupby(['why', 'who']).size().unstack(fill_value=0); x['all'] = x.sum(axis=1); x['MOTA points'] = (100 * x['all'] / N).round(2); x['out of view'] = A[~A.fov].groupby('why').size(); x['agents'] = A.groupby('why').apply(lambda g: g.groupby(['w', 'id']).ngroups); print(x.fillna(0).to_string())
    print('\nmedians'); print(A.groupby('why')[['speed', 'L', 'W', 'h', 'hits', 'dyn', 'conf']].median().round(2).to_string()); g = A[A.why == 'waiting']; print('\nwaiting: hits when it waits', pd.cut(g.hits, [0, 5, 10, 20, 50, 1e9]).value_counts(sort=False).to_dict())
