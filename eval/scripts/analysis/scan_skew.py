#!/usr/bin/env python3
"""Is a scan already corrected for the robot's motion during its own turn? (28/12) Measured on the LiDAR and its poses alone, still scene. A scan taken while the robot turns at w is laid on a scan of the same place taken
while it did not turn; for each of 8 sectors of azimuth the yaw d that lays its points best is searched. If the points were taken at different instants of the turn and not corrected, d = w x (time of the sector):
the slope of d on w goes through ~100 ms around the circle. Corrected: the same for all sectors. SKEW=0.1 adds a known distortion of 100 ms per turn, to check that the tool sees it.
POSE=-0.08: the scans are placed with the robot's pose of that much later (earlier if negative) than their stamp: the common offset must go to 0 at the true instant. The common offset is the stamp error of the scan against the odometry.
usage (evaluation container): scan_skew.py <coda_windows dir> <window> ..."""
import os, sys
import numpy as np, rosbag2_py as r
from multiprocessing import Pool
from scipy.spatial import cKDTree
from rclpy.serialization import deserialize_message as de
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
SK = float(os.environ.get('SKEW', 0)); PO = float(os.environ.get('POSE', 0)); D = sys.argv[1]; YAW = np.radians(np.arange(-5, 5.01, .1))
def rot(x, y, z, w): return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def read(p, tp, T):
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=p, storage_id=''), r.ConverterOptions('', '')); R.set_filter(r.StorageFilter(topics=[tp]))
    while R.has_next(): yield de(R.read_next()[1], T)
def one(w):
    b = f'{D}/coda{w}'; st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; od = [(st(m), m.pose.pose) for m in read(b + '_odom', '/odometry/filtered', Odometry)]; t = np.array([x[0] for x in od]); M = np.array([np.r_[np.c_[rot(*(getattr(p.orientation, k) for k in 'xyzw')), [p.position.x, p.position.y, p.position.z]], [[0, 0, 0, 1]]] for _, p in od])
    yaw = np.unwrap(np.arctan2(M[:, 1, 0], M[:, 0, 0])); om = np.array([(yaw[min(i + 2, len(t) - 1)] - yaw[max(i - 2, 0)]) / (t[min(i + 2, len(t) - 1)] - t[max(i - 2, 0)]) for i in range(len(t))])
    TL = None
    for m in read(b, '/tf_static', TFMessage):
        for q in m.transforms:
            if 'velodyne' in q.child_frame_id: v = q.transform; TL = np.eye(4); TL[:3, :3] = rot(v.rotation.x, v.rotation.y, v.rotation.z, v.rotation.w); TL[:3, 3] = v.translation.x, v.translation.y, v.translation.z
    def at(x):      # pose at the instant x, between the two around it
        j = int(np.clip(np.searchsorted(t, x), 1, len(t) - 1)); a = np.clip((x - t[j - 1]) / (t[j] - t[j - 1]), 0, 1); U, _, V = np.linalg.svd((1 - a) * M[j - 1][:3, :3] + a * M[j][:3, :3]); G = np.eye(4); G[:3, :3] = U @ V; G[:3, 3] = (1 - a) * M[j - 1][:3, 3] + a * M[j][:3, 3]; return G
    if PO: M = np.array([at(x + PO) for x in t])
    assert TL is not None, f'{w}: no LiDAR transform'
    turn = np.where(np.abs(om) > np.radians(12))[0]; calm = np.where(np.abs(om) < np.radians(4))[0]
    if len(turn) < 8 or len(calm) < 5: return []
    turn = turn[np.linspace(0, len(turn) - 1, min(len(turn), 45)).astype(int)]; ref = {}
    for i in turn:
        d = np.hypot(*(M[calm, :2, 3] - M[i, :2, 3]).T); k = np.argsort(d + .15 * np.abs(t[calm] - t[i]))[0]
        if d[k] < 3: ref[i] = calm[k]
    need = set(ref) | set(ref.values()); C = {}
    for m in read(b, '/velodyne_points', PointCloud2):
        i = int(np.argmin(np.abs(t - st(m))))
        if i not in need or abs(t[i] - st(m)) > .02: continue
        q = pc.read_points(m, field_names=('x', 'y', 'z')); X = np.column_stack([q['x'], q['y'], q['z']]).astype(float); X = X[np.isfinite(X).all(1)]; n = np.hypot(X[:, 0], X[:, 1]); C[i] = X[(n > 3) & (n < 25) & (X[:, 2] > -.4) & (X[:, 2] < 2.5)]
    R = []; rng = np.random.default_rng(0)
    for i, k in ref.items():
        if i not in C or k not in C: continue
        X = C[i]; az = np.arctan2(X[:, 1], X[:, 0])
        if SK: a = om[i] * SK * (az / (2 * np.pi)); c, s = np.cos(a), np.sin(a); X = np.c_[c * X[:, 0] - s * X[:, 1], s * X[:, 0] + c * X[:, 1], X[:, 2]]
        T = (M[k] @ TL); tree = cKDTree((C[k] @ T[:3, :3].T + T[:3, 3])); T = M[i] @ TL; o = T[:3, 3]
        for h in range(8):
            q = X[(az >= -np.pi + h * np.pi / 4) & (az < -np.pi + (h + 1) * np.pi / 4)]
            if len(q) < 400: continue
            q = q[rng.choice(len(q), 400, replace=False)] @ T[:3, :3].T
            sc = []
            for y in YAW: c, s = np.cos(y), np.sin(y); dd, _ = tree.query(np.c_[c * q[:, 0] - s * q[:, 1], s * q[:, 0] + c * q[:, 1], q[:, 2]] + o, distance_upper_bound=.3); sc.append(np.mean(np.exp(-(np.minimum(dd, .3) / .1) ** 2)))
            sc = np.array(sc); j = int(sc.argmax())
            if 0 < j < len(YAW) - 1 and sc[j] > .4 and sc[j] - np.median(sc) > .1: R.append((w, i, h, om[i], YAW[j]))
    return R
if __name__ == '__main__':
    with Pool(9) as P: A = P.map(one, sys.argv[2:], chunksize=1)
    R = np.array([x[1:] for x in sum(A, [])])
    print(f'skew added {SK * 1e3:.0f} ms per turn; {len(R)} sector measures, {len(set(R[:, 0]))} scans'); g = []
    fit = lambda q: np.median(q[:, 3] / q[:, 2]) * 1e3; rng = np.random.default_rng(1)
    for h in range(8):
        q = R[R[:, 1] == h]
        if len(q) < 15: print(h, 'too few', len(q)); continue
        b = [fit(q[rng.integers(0, len(q), len(q))]) for _ in range(300)]; g.append((-157.5 + 45 * h, fit(q), len(q))); print(f'azimuth {-157.5 + 45 * h:+7.1f} deg: time of the sector {fit(q):+6.1f} ms  95% [{np.quantile(b, .025):+.0f}, {np.quantile(b, .975):+.0f}]  n {len(q)}')
    g = np.array(g); a = np.polyfit(g[:, 0], g[:, 1], 1, w=np.sqrt(g[:, 2])); print(f'over the whole turn: {a[0] * 360:+.0f} ms')
    for w, a in zip(sys.argv[2:], A):
        q = np.array([x[1:] for x in a])
        if len(q) >= 30: b = [fit(q[np.isin(q[:, 0], rng.choice(np.unique(q[:, 0]), len(np.unique(q[:, 0]))))]) for _ in range(200)]; print(f'{w:6s} common offset {fit(q):+6.1f} ms  95% [{np.quantile(b, .025):+.0f}, {np.quantile(b, .975):+.0f}]  scans {len(np.unique(q[:, 0]))}; median |yaw error| {np.degrees(np.median(np.abs(q[:, 3]))):.2f} deg')
