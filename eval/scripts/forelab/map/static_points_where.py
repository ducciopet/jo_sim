#!/usr/bin/env python3
"""ForeLab maps (22/12): which boxes take points out of the static region (> 1.5 m from every position a helmeted person ever has)?
Points of the raw scans (every 10th) inside each method's boxes, box inflated by the 0.4 m margin of config_bbox_rejection.json (the
velocity-dependent part is NOT reproduced), attributed to the box: state, class (SINS), and distance of the box centre to the nearest
person at that instant. usage: static_points_where.py <moving|steady> -> eval/results/forelab/map/static_points_where_<seq>.json"""
import collections, json, sys
from pathlib import Path
import numpy as np, pandas as pd
from rosbags.highlevel import AnyReader
from scipy.spatial import cKDTree
J = Path(__file__).resolve().parents[4]; sys.path[:0] = [str(J / 'eval')]
import map_eval as M   # noqa: E402
from harness.ros_io import load_obstacles, load_track_classes   # noqa: E402
from harness.tracks import objects   # noqa: E402
q = f'forelab_{sys.argv[1]}'; FL = J / 'bags/forelab_loq'; g = pd.read_csv(FL / 'prepared_calib' / f'{q}_gt.csv'); g = g[g.track_id >= 0]; region = cKDTree(g[['x', 'y']].to_numpy())
gt = {t: d[['x', 'y']].to_numpy() for t, d in g.groupby('t_ns')}; gts = np.array(sorted(gt)); sh = M.shared_odom(q, FL / 'prepared_calib' / f'odom_{q}'); ot = np.array([o[0] for o in sh])
with AnyReader([FL / 'runs' / f'S2_{q}']) as r:
    tf = {tr.child_frame_id: M.T_of(tr.transform.translation, tr.transform.rotation) for c, _, raw in r.messages([c for c in r.connections if c.topic == '/tf_static']) for tr in r.deserialize(raw, c.msgtype).transforms}
Tbv = tf['velodyne']; cls = load_track_classes(FL / 'runs' / f'S2_{q}'); B = {}
for n, p in (('SINS', FL / 'runs' / f'S2_{q}'), ('Dynablox', J / f'bags/replay/obs_dynabloxF_{q}'), ('LV-DOT', J / f'bags/replay/obs_lvdotF_{q}')):
    o = objects(load_obstacles(p)[0]); o = o[o.state.isin(['dynamic', 'potentially_dynamic'])]; B[n] = ({t: d for t, d in o.groupby('t_ns')}, np.array(sorted(o.t_ns.unique())))
out = {n: collections.Counter() for n in B}; tot = 0
with AnyReader([J / 'bags/final_scratch/map_forelab/in' / q]) as r:
    for k, (c, _, raw) in enumerate(r.messages([c for c in r.connections if c.topic == '/velodyne_points'])):
        if k % 10: continue
        m = r.deserialize(raw, c.msgtype); t = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec; P = M.xyz_of(m); P = P[np.linalg.norm(P, axis=1) > 0.5]
        P = (sh[int(np.argmin(abs(ot - t / 1e9)))][1] @ Tbv @ np.c_[P, np.ones(len(P))].T).T[:, :3]; P = P[(region.query(P[:, :2])[0] > 1.5) & (P[:, 2] > -0.27)]; tot += len(P); now = gt[gts[np.argmin(abs(gts - t))]]
        for n, (D, ts) in B.items():
            j = ts[np.argmin(abs(ts - t))]
            if abs(int(j) - t) > 0.15e9: continue
            free = np.ones(len(P), bool)
            for b in D[j].itertuples():
                dx, dy = P[:, 0] - b.x, P[:, 1] - b.y; co, s = np.cos(b.yaw), np.sin(b.yaw)
                h = free & (abs(co * dx + s * dy) <= b.l / 2 + .4) & (abs(-s * dx + co * dy) <= b.w / 2 + .4) & (abs(P[:, 2] - b.z) <= b.h / 2 + .4)
                if not h.any(): continue
                free &= ~h; d = np.hypot(now[:, 0] - b.x, now[:, 1] - b.y).min(); lab = (('D' if b.state == 'dynamic' else 'PD') + ' ' + (cls.get((int(j), int(b.track_id)), '') or 'no class')) if n == 'SINS' else 'box'
                out[n][f"{lab} | {'on a person (<1 m)' if d < 1 else 'no helmeted person within 1 m'}"] += int(h.sum())
res = {n: dict(removed_share=sum(c.values()) / tot, by_box={k: v / tot for k, v in c.most_common()}) for n, c in out.items()}; res['static_points_sampled'] = tot
json.dump(res, open(J / f'eval/results/forelab/map/static_points_where_{q}.json', 'w'), indent=1)
for n in B: print(n, f"{100 * res[n]['removed_share']:.1f}% of the static-region points inside its boxes:", {k: f'{100 * v:.2f}%' for k, v in list(res[n]['by_box'].items())[:8]})
