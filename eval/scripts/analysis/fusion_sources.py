#!/usr/bin/env python3
"""Fused boxes on the annotated agents in a camera view, by the sensors they are made of, moving against still (28/12, recorded complete runs; fused/detections3d carries the sensors: L LiDAR, F front, S stereo).
split = in the same scan the agent has one box without camera points and another without LiDAR points: the two sensors saw it and were not joined. Agents with another one within 1 m of their box are left out.
usage (SINS container): fusion_sources.py <coda_windows dir> <run bag>=<window> ..."""
import csv, sys, numpy as np, rosbag2_py as r
from multiprocessing import Pool
from collections import Counter, defaultdict
from rclpy.serialization import deserialize_message as de
from vision_msgs.msg import Detection3DArray
D = sys.argv[1]; VEH = ('Car', 'Pickup Truck', 'Delivery Truck', 'Service Vehicle', 'Utility Vehicle', 'Bus')
def one(a):
    p, w = a.split('='); R = r.SequentialReader(); R.open(r.StorageOptions(uri=p, storage_id=''), r.ConverterOptions('', '')); R.set_filter(r.StorageFilter(topics=['/sins/dbscan_detector/fused/detections3d'])); fu = {}
    while R.has_next(): _, x, _ = R.read_next(); m = de(x, Detection3DArray); fu[m.header.stamp.sec * 10**9 + m.header.stamp.nanosec] = [(d.bbox.center.position.x, d.bbox.center.position.y, max(d.bbox.size.x, d.bbox.size.y), d.results[0].hypothesis.class_id if d.results else '?') for d in m.detections]
    fk = np.array(sorted(fu)); G = defaultdict(list); T = defaultdict(list)
    for g in csv.DictReader(open(f'{D}/coda{w}_gt.csv')):
        if g['class']: q = (int(g['t_ns']), int(g['track_id']), float(g['x']), float(g['y']), float(g['l']), float(g['w']), float(g['yaw']), g['class'], g['in_fov'] == 'True'); G[q[0]].append(q); T[q[1]].append((q[0] / 1e9, q[2], q[3]))
    T = {i: np.array(sorted(v)) for i, v in T.items()}; O = []
    for t, V in G.items():
        k = fk[np.argmin(np.abs(fk - t))]
        if abs(int(k) - t) > 3e7: continue
        for g in V:
            if not g[8]: continue
            if any(o[1] != g[1] and np.hypot(o[2] - g[2], o[3] - g[3]) < 1. + max(o[4:6]) / 2 + max(g[4:6]) / 2 for o in V): continue
            q = T[g[1]]; q = q[np.abs(q[:, 0] - t / 1e9) <= .51]
            if len(q) < 3: continue
            v = np.hypot(*(q[-1, 1:] - q[0, 1:])) / (q[-1, 0] - q[0, 0]); cs, sn = np.cos(g[6]), np.sin(g[6]); B = []
            for b in fu[k]:
                dx, dy = b[0] - g[2], b[1] - g[3]
                if abs(cs * dx + sn * dy) <= g[4] / 2 + .5 and abs(-sn * dx + cs * dy) <= g[5] / 2 + .5: B.append(b)
            s = [b[3] for b in B]; L = [b[2] for b in B if '+' in b[3] and 'L' in b[3]]; O.append((w, g[1], g[7], v, len(B), any('L' in x for x in s) and any(x and 'L' not in x for x in s) and any(x == 'L' for x in s), any('L' in x and '+' in x for x in s), max(L) - max(g[4:6]) if L else np.nan))
    return O
with Pool(5) as P: O = sum(P.map(one, sys.argv[2:]), [])
for nm, f in (('people, bikes', lambda c: c not in VEH), ('vehicles', lambda c: c in VEH)):
    for v, lo, hi in (('still < 0.15', 0, .15), ('0.5-1', .5, 1), ('1-1.5', 1, 1.5), ('1.5-2.5', 1.5, 2.5), ('> 2.5 m/s', 2.5, 99)):
        q = [o for o in O if f(o[2]) and lo <= o[3] < hi]
        if q: e = np.array([o[7] for o in q]); e = e[~np.isnan(e)]; print(f'{nm:14s} {v:12s} rows {len(q):5d} agents {len({o[:2] for o in q}):3d} | joined LiDAR + camera {np.mean([o[6] for o in q]):.0%} | split {np.mean([o[5] for o in q]):.1%} | 2+ boxes {np.mean([o[4] > 1 for o in q]):.0%} | joined box - annotated length, cm median {100 * np.median(e) if len(e) else np.nan:+.0f} p90 {100 * np.quantile(e, .9) if len(e) else np.nan:+.0f}')
