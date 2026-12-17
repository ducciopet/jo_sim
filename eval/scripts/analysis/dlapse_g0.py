#!/usr/bin/env python3
"""D-state lapses of G0 (user 18/12: analysis before any A/B). For every MOVING GT row missed (e3, merged, 1 m) within 1 s after a
tick where the same agent was matched to a published DYNAMIC track P, what happened to P at the missed tick:
  pub_far      P still published but > 1 m from the agent (or matched to another agent)
  int_static   P on /sins/tracker/tracks with state static (unpublished: motion evidence lapsed)
  int_other    P on /sins/tracker/tracks dynamic/PD but not in the published output (filtered)
  gap_returns  P absent (missed tick: unmatched, never published while coasting in G0) and P is back within 2 s
  lost         P absent and never back within 2 s
plus: a fused detection within 1 m of the agent at that tick, and another track within 1 m.
Source code facts: sins 220a266 src/tracker_node.cpp publish(): unconfirmed and unmatched (coasting) tracks are skipped before
/sins/tracker/tracks and the output (track_publish_coasting_ticks 0 in G0). usage: dlapse_g0.py OUTDIR"""
import os, sys
OUTD = sys.argv[1]; sys.argv = sys.argv[:1]
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import gap_vm2 as G
import numpy as np, pandas as pd
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from rosbags.highlevel import AnyReader
D, CE, PM = G.D, G.CE, G.PM

def tracks_with_ids(bag, topic):
    T, B = [], []
    with AnyReader([Path(bag)], default_typestore=PM.typestore()) as r:
        for c, _, raw in r.messages([c for c in r.connections if c.topic == topic]):
            m = r.deserialize(raw, c.msgtype)
            B.append({d.id: (d.bbox.center.position.x, d.bbox.center.position.y, d.results[0].hypothesis.class_id if d.results else '') for d in m.detections})
            T.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    o = np.argsort(T); return np.array(T)[o], [B[i] for i in o]

def at(T, B, t):
    i = np.searchsorted(T, t + 1e-6) - 1
    return B[i] if i >= 0 and t - T[i] <= PM.MAXAGE else {}

def one(job):
    a, w, k = job
    run = D.N / a / f'{w}_r{k}' / f'{D.tag(a, k)}_v2_{D.win(w)}'
    A = D.args_e3(w, run)
    odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, fr, odom, CE.odom_ground_z(A.odom), A)
    raw = pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    fovt = {i: (g['t_ns'].to_numpy() / 1e9, (g['in_fov'].astype(str) == 'True').to_numpy()) for i, g in raw.sort_values('t_ns').groupby('track_id')}
    cfg = G.EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = G.make_grid(gt, cfg); GG = G.sample_gt(gt, grid, cfg); P = G.sample_pred(pred, grid, cfg)
    TT, TB = tracks_with_ids(run, '/sins/tracker/tracks')
    FT, FB = PM.boxes(run, '/sins/dbscan_detector/fused/detections3d')
    last = {}; rows = []
    # presence of each internal track id over time, to know whether P comes back
    seen = {}
    for t, b in zip(TT, TB):
        for i in b: seen.setdefault(i, []).append(t)
    seen = {i: np.array(v) for i, v in seen.items()}
    for tg, gts, ps in zip(grid, GG, P):
        m, _ = G._match(gts, ps, 1.0); gi2p = {i: j for i, j, _ in m}; matched_p = {j for _, j, _ in m}
        pub = {int(p[0]): (p[1], p[2], p[3]) for p in ps}
        intr = at(TT, TB, tg); fus = PM.at(FT, FB, tg)
        for i, (gid, x, y, st) in enumerate(gts):
            if i in gi2p:
                p = ps[gi2p[i]]
                if p[3] == 'dynamic': last[gid] = (tg, int(p[0]))
                continue
            if st != 'dynamic' or gid not in last or tg - last[gid][0] > 1.0: continue
            t0, pid = last[gid]; key = f'track_{pid}'
            ft, fv = fovt.get(gid, (np.array([tg]), np.array([False])))
            if pid in pub:
                cause = 'pub_far'
            elif key in intr:
                cause = 'int_static' if intr[key][2] == 'static' else 'int_other'
            else:
                s = seen.get(key, np.array([]))
                cause = 'gap_returns' if np.any((s > tg) & (s <= tg + 2.0)) else 'lost'
            det = any(np.hypot(b[0] - x, b[1] - y) <= 1.0 for b in fus)
            other = any(np.hypot(v[0] - x, v[1] - y) <= 1.0 for kk, v in intr.items() if kk != key)
            rows.append(dict(w=w, k=k, gid=gid, dt=round(tg - t0, 1), fov=bool(fv[int(np.argmin(np.abs(ft - tg)))]), cause=cause, det1m=det, other_track1m=other))
    return rows

if __name__ == '__main__':
    reps = (1, 2, 3, 4, 6)
    jobs = [('G0', w, k) for w in G.WS for k in reps if (D.N / 'G0' / f'{w}_r{k}').is_dir()]
    with ProcessPoolExecutor(4) as ex: res = list(ex.map(one, jobs))
    df = pd.DataFrame([x for r in res for x in r]); n = len(reps)
    df.to_csv(OUTD + '/dlapse_g0.csv.gz', index=False)
    print('jobs', len(jobs), 'rows/rep', len(df) / n)
    print((df.groupby(['cause', 'fov']).size() / n).round(1).unstack().fillna(0).to_string())
    print((df.groupby(['cause', 'det1m', 'other_track1m']).size() / n).round(1).to_string())
    print((df.groupby(['w', 'cause']).size() / n).round(1).unstack().fillna(0).to_string())
