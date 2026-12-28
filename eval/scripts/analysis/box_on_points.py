#!/usr/bin/env python3
"""Do CODa's annotated boxes sit on the points of their own scan while the robot turns? (28/12) Everything in the LiDAR frame of the scan, so no pose enters. For each annotated agent (>= 40 points, alone within 1 m)
e = sideways offset (perpendicular to the line of sight) of its points from the box centre, minus the agent's own median offset. If the boxes were drawn in the world with poses late by T, e grows as T x turn rate x range:
T = robust slope of e on (turn rate x range). 0 = the boxes follow the points.
usage (evaluation container): box_on_points.py <coda_windows dir> <window> ..."""
import sys, numpy as np, pandas as pd, rosbag2_py as r
from multiprocessing import Pool
from rclpy.serialization import deserialize_message as de
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc
sys.path.insert(0, 'eval')
from harness.ros_io import load_odometry
from scan_skew import read, rot
from nav_msgs.msg import Odometry
import json
D = '' ; 
def one(a):
    D, w = a; b = f'{D}/coda{w}'; O = [(m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, m.pose.pose) for m in read(b + '_odom', '/odometry/filtered', Odometry)]; t = np.array([x[0] for x in O]); M = [np.r_[np.c_[rot(*(getattr(p.orientation, k) for k in 'xyzw')), [p.position.x, p.position.y, p.position.z]], [[0, 0, 0, 1]]] for _, p in O]; yaw = np.unwrap([np.arctan2(m[1, 0], m[0, 0]) for m in M]); TL = np.array(json.load(open(b + '_gt.json'))['T_base_velodyne'])
    g = pd.read_csv(b + '_gt.csv', keep_default_na=False); g = g[g.track_id != -1]; g = g.astype({k: float for k in 'x y z yaw l w h npts'.split()}); by = dict(list(g.groupby('t_ns'))); R = []
    for m in read(b, '/velodyne_points', PointCloud2):
        s = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        if s not in by: continue
        i = int(np.argmin(np.abs(t - s))); lo, hi = max(i - 2, 0), min(i + 2, len(t) - 1); om = (yaw[hi] - yaw[lo]) / ((t[hi] - t[lo]) / 1e9); W = np.linalg.inv(M[i] @ TL); q = pc.read_points(m, field_names=('x', 'y', 'z')); X = np.column_stack([q['x'], q['y'], q['z']]).astype(float); X = X[np.isfinite(X).all(1)]
        G = by[s]; C = np.c_[G[['x', 'y', 'z']], np.ones(len(G))] @ W.T
        for k, (gg, c) in enumerate(zip(G.itertuples(), C[:, :3])):
            rg = np.hypot(c[0], c[1])
            if gg.npts < 40 or rg < 2 or rg > 20 or max(gg.l, gg.w) > 2.5 or any(j != k and np.hypot(*(C[j, :2] - c[:2])) < 1 + gg.l / 2 + max(G.l.iloc[j], G.w.iloc[j]) / 2 for j in range(len(C))): continue
            d = X - c; p = d[(np.hypot(d[:, 0], d[:, 1]) < max(gg.l, gg.w) / 2 + .6) & (d[:, 2] > -gg.h / 2 + .25) & (d[:, 2] < gg.h / 2 + .1)]
            if len(p) < 30: continue
            n = np.array([-c[1], c[0]]) / rg; R.append((w, gg.track_id, s, om, rg, float(np.median(p[:, :2] @ n))))
    return R
if __name__ == '__main__':
    with Pool(9) as P: A = pd.DataFrame(sum(P.map(one, [(sys.argv[1], w) for w in sys.argv[2:]]), []), columns='w id t om rg e'.split())
    A['e'] -= A.groupby(['w', 'id']).e.transform('median'); rng = np.random.default_rng(0)
    def fit(q): x = (q.om * q.rg).to_numpy(); y = q.e.to_numpy(); return 1e3 * np.median(y[np.abs(x) > .8] / x[np.abs(x) > .8])
    for w, q in list(A.groupby('w')) + [('ALL', A)]:
        z = q[(q.om * q.rg).abs() > .8]
        if len(z) < 25: print(w, 'too few', len(z)); continue
        ids = list(z.groupby(['w', 'id']).groups); by = dict(list(z.groupby(['w', 'id']))); bs = [fit(pd.concat([by[ids[k]] for k in rng.integers(0, len(ids), len(ids))])) for _ in range(200)]; print(f'{w:6s} rows while turning {len(z):4d} agents {len(ids):3d} | points against box: {fit(z):+6.1f} ms  95% [{np.quantile(bs, .025):+.0f}, {np.quantile(bs, .975):+.0f}]')
