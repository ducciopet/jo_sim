#!/usr/bin/env python3
"""track_occupied_share (sins v10-vehbox, 24/12): does the node do what the rule says? Same process: the rule recomputed here on the tracks it publishes (/sins/tracker/tracks,
before the output rules) and the recorded /sins/lidar/above_ground, compared by id with the obstacles it publishes: hit and unclassified -> absent, hit and classified -> potentially
dynamic, no hit -> dynamic. Vehicles are left out: their published box is another one (track_vehicle_box).
usage (evaluation container): occupied_live.py <bag> [<tracks topic> <obstacles topic>]"""
import sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; sys.path.insert(0, str(J / 'eval'))
import numpy as np
from collections import Counter
from scipy.spatial import cKDTree
from harness.ros_io import AnyReader, _connections, stamp_ns, typestore, yaw_from_quat
def read(b, topic):
    with AnyReader([Path(b)], default_typestore=typestore()) as r:
        for c, _, x in r.messages(_connections(r, topic=topic)): yield r.deserialize(x, c.msgtype)
def boxes(b, topic):
    return {stamp_ns(m.header): [(o.track_id, o.pose.position.x, o.pose.position.y, o.pose.position.z, o.size.x, o.size.y, o.size.z, yaw_from_quat(o.pose.orientation), o.twist.linear.x, o.twist.linear.y, int(o.status)) for o in m.obstacles] for m in read(b, topic)}
def share(o, P, Q, robot):
    _, x, y, z, l, w, h, yaw, *_ = o; c, s = np.cos(yaw), np.sin(yaw); dx, dy = P[:, 0] - x, P[:, 1] - y
    u = P[(np.abs(c * dx + s * dy) <= l / 2 + .05) & (np.abs(-s * dx + c * dy) <= w / 2 + .05) & (np.abs(P[:, 2] - z) <= h / 2)]
    return np.nan if len(u) < 5 else np.isfinite(Q.query(u[::max(1, len(u) // 200)], distance_upper_bound=max(.15, .02 * np.hypot(x - robot[0], y - robot[1])))[0]).mean()
def tracks(b, topic):
    return {stamp_ns(m.header): [(int(d.id.split('_')[-1]), d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.center.position.z, d.bbox.size.x, d.bbox.size.y, d.bbox.size.z, yaw_from_quat(d.bbox.center.orientation), d.results[0].pose.pose.position.x, d.results[0].pose.pose.position.y, d.results[1].hypothesis.class_id if len(d.results) > 1 else '')
            for d in m.detections if d.results[0].hypothesis.class_id == 'dynamic'] for m in read(b, topic)}
if __name__ == '__main__':
    b, tt, ot = (sys.argv[1:] + ['/sins/tracker/tracks', '/perception/tracked_dynamic_obstacles'][len(sys.argv) - 2:])[:3]
    tr, ob = tracks(b, tt), boxes(b, ot); C = {stamp_ns(m.header): np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :3].astype(float) for m in read(b, '/sins/lidar/above_ground')}
    od = np.array([(stamp_ns(m.header), m.pose.pose.position.x, m.pose.pose.position.y) for m in read(b, '/odometry/filtered')]); T = np.array(sorted(C)); tree = {}; n = Counter(); bad = []
    for t in sorted(set(tr) & set(ob)):
        a = {r[0]: r[10] for r in ob[t]}; near = T[np.argmin(np.abs(T - (t - 1e9)))]; ok = t in C and abs(near - t + 1e9) <= 6e7; n['scans'] += 1; n['scans without the two clouds'] += not ok
        for o in tr[t]:
            if o[10] in ('car', 'truck', 'bus'): n['vehicles left out'] += 1; continue
            n['dynamic rows'] += 1; s = -1.
            if ok and np.hypot(o[8], o[9]) > max(o[4], o[5]):
                n['asked'] += 1
                if near not in tree: tree[near] = cKDTree(C[near])
                s = share(o, C[t], tree[near], od[np.argmin(np.abs(od[:, 0] - t)), 1:])
            want = 1 if not s >= .8 else 2 if o[10] else None; got = a.get(o[0]); n['hits'] += want != 1; n['equal'] += want == got
            if want != got: bad.append((t % 10**12 // 10**6, o[0], o[10], round(float(s), 3), want, got))
    k = [len(p) for p in C.values()]; print(b.split('/')[-2], dict(n)); print('   different:', len(bad), bad[:15]); print(f'   clouds {len(C)}, points median {np.median(k):.0f} max {max(k)}, {np.median(k) * 12 / 1e3:.0f} kB')
