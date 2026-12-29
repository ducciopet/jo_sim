#!/usr/bin/env python3
"""Where the missed agents without any published track get lost (29/12). Rows: link 'b' of class_life.py. The LiDAR chain (preprocessing, static_structures, dbscan) is replayed on the window's scans and recorded; the camera part is not replayed.
Points are counted in the annotated box grown by 0.1 m, without its lowest 0.15 m. First cause that applies:
  1 few returns        raw scan < 8 points (lidar_min_points)
  2 ground             < 8 left above ground
  3 wall               < 8 after preprocessing, and most of the lost ones have no kept point within 0.3 m (the voxel keeps one nearby)
  4 thinned            < 8 after preprocessing, the points are there but the voxel leaves too few
  5 not clustered      >= 8 points, no LiDAR box on the agent
  6 not fused          a LiDAR box, no fused object
  7 object             a fused object and no published track: still without a class = not published by design; moving = not yet confirmed or not associated
usage (evaluation container): notrack_stage.py <rows csv.gz> <replay dir> <windows dir> <out csv.gz>"""
import sys, os; from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]; F, RD, D, OUT = sys.argv[1:5]
import numpy as np, pandas as pd, rosbag2_py as rb
from multiprocessing import Pool
from scipy.spatial import cKDTree
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2 as pc
from harness.ros_io import stamp_ns, yaw_from_quat
def reader(p, topics):
    r = rb.SequentialReader(); r.open(rb.StorageOptions(uri=str(p), storage_id='mcap'), rb.ConverterOptions('', '')); T = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}; r.set_filter(rb.StorageFilter(topics=topics))
    while r.has_next():
        k, x, _ = r.read_next(); yield k, de(x, T[k])
def rot(q): x, y, z, w = q.x, q.y, q.z, q.w; return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
def T4(q, p): M = np.eye(4); M[:3, :3] = rot(q); M[:3, 3] = p.x, p.y, p.z; return M
def inside(P, a, g=.1): c, s = np.cos(a.yaw), np.sin(a.yaw); d = P - (a.x, a.y, a.z); return (np.abs(c * d[:, 0] + s * d[:, 1]) <= a.l / 2 + g) & (np.abs(-s * d[:, 0] + c * d[:, 1]) <= a.w / 2 + g) & (d[:, 2] <= a.h / 2 + g) & (d[:, 2] >= -a.h / 2 + .15)
def one(w):
    A = pd.read_csv(F, keep_default_na=False); A = A[(A.w == w) & A.link.str.startswith('b')]; g = pd.read_csv(f'{D}/coda{w}_gt.csv', keep_default_na=False); g = g[g['class'] != '']; num = 'x y z l w h yaw npts'.split(); g[num] = g[num].astype(float); by = {i: q for i, q in g.groupby('track_id')}
    want = []; 
    for r in A.itertuples(): q = by[int(r.id)]; a = q[q.t_ns == int(r.ann)].iloc[0]; want.append((r, a, int(r.ann)))
    od = {}; cl = {}; det = {}; walls = {}; static = {}; frames = {}
    for k, m in reader(f'{RD}/{w}/bag', ['/sins/lidar/above_ground', '/sins/lidar/processed', '/sins/dbscan_detector/lidar/detections3d', '/odometry/filtered', '/tf_static']):
        if k == '/odometry/filtered': od[stamp_ns(m.header)] = T4(m.pose.pose.orientation, m.pose.pose.position); frames['odom'] = (m.header.frame_id, m.child_frame_id)
        elif k == '/tf_static':
            for t in m.transforms: static[t.header.frame_id, t.child_frame_id] = T4(t.transform.rotation, t.transform.translation)
        elif k.endswith('3d'): det[stamp_ns(m.header)] = [(q.bbox.center.position.x, q.bbox.center.position.y, q.bbox.size.x, q.bbox.size.y, yaw_from_quat(q.bbox.center.orientation), q.bbox.size.z) for q in m.detections]
        else: cl.setdefault(k.split('/')[-1], {})[stamp_ns(m.header)] = pc.read_points_numpy(m, field_names=('x', 'y', 'z')); frames[k.split('/')[-1]] = m.header.frame_id
    need = {x[2] for x in want}; raw = {}
    for k, m in reader(f'{D}/coda{w}', ['/velodyne_points']):
        t = stamp_ns(m.header)
        if any(abs(t - n) < 3e7 for n in need): raw[t] = pc.read_points_numpy(m, field_names=('x', 'y', 'z')); frames['raw'] = m.header.frame_id
    L = next((v for (p, c), v in static.items() if c == frames['raw']), np.eye(4)); ot = np.array(sorted(od))
    def glob(name, t):
        c = raw if name == 'raw' else cl[name]; ts = np.array(sorted(c)); s = int(ts[np.argmin(np.abs(ts - t))])
        if abs(s - t) > 3e7: return None
        P = c[s].astype(float); P = P[np.isfinite(P).all(1)]
        if frames[name] == frames['odom'][0]: return P
        M = od[int(ot[np.argmin(np.abs(ot - s))])]; M = M @ L if frames[name] == frames['raw'] else M; return P @ M[:3, :3].T + M[:3, 3]
    cache = {}; R = []; dts = np.array(sorted(det))
    for r, a, t in want:
        if t not in cache: cache = {t: {n: glob(n, t) for n in ('raw', 'above_ground', 'processed')}}
        C = cache[t]
        if any(v is None for v in C.values()): R.append(dict(w=w, id=r.id, t=r.t, cause='0 no scan')); continue
        n = {k: int(inside(v, a).sum()) for k, v in C.items()}; ab = C['above_ground'][inside(C['above_ground'], a)]
        far = float((cKDTree(C['processed']).query(ab)[0] > .3).mean()) if len(ab) else 0.; s = int(dts[np.argmin(np.abs(dts - t))]); B = det[s] if abs(s - t) < 3e7 else None
        def cov(b): dx, dy = a.x - b[0], a.y - b[1]; c, q = np.cos(b[4]), np.sin(b[4]); return np.hypot(dx, dy) <= .5 or (abs(c * dx + q * dy) <= b[2] / 2 + .3 and abs(-q * dx + c * dy) <= b[3] / 2 + .3)
        lid = [b for b in B if cov(b)] if B is not None else None; obj = int(r.ndet) > 0
        cause = '7 object' if obj else '1 few returns' if n['raw'] < 8 else '2 ground' if n['above_ground'] < 8 else ('3 wall' if far >= .5 else '4 thinned') if n['processed'] < 8 else '0 LiDAR boxes missing' if lid is None else '5 not clustered' if not lid else '6 not fused'
        R.append(dict(w=w, id=r.id, t=r.t, t_ns=t, late=abs(int(r.ann) - int(r.t_ns)) > 1e6, grp=r.grp, state=r.state, rng=float(r.rng), same_npts=int(a.npts) == int(r.npts), raw=n['raw'], above=n['above_ground'], proc=n['processed'], far=round(far, 2), lidar=-1 if lid is None else len(lid), dcls=r.dcls, yolo=r.ycls != '', imgs=int(r.imgs) > 0, cause=cause))
    return R, (w, frames)
if __name__ == '__main__':
    pd.set_option('display.width', 220); pd.set_option('display.max_rows', 200); W = sorted(p.parent.name for p in Path(RD).glob('*/bag'))
    with Pool(5) as P: q = P.map(one, W, chunksize=1)
    A = pd.DataFrame(sum((x[0] for x in q), [])); A.to_csv(OUT, index=False); print(q[0][1]); print('rows', len(A), '| annotation found again (same LiDAR point count):', A.same_npts.mean().round(3))
    print(A.groupby(['cause', 'grp', 'state']).size().unstack([1, 2], fill_value=0).assign(all=lambda x: x.sum(axis=1)).to_string()); print(A.groupby(['cause', 'w']).size().unstack(fill_value=0).to_string())
    print(A.groupby('cause')[['raw', 'above', 'proc', 'far', 'rng']].median().to_string()); O = A[A.cause == '7 object'].assign(seen=lambda x: np.where(~x.imgs, 'outside the images', np.where(x.yolo, 'YOLO sees it', 'YOLO does not'))); print(O.groupby(['state', 'grp', 'seen', O.dcls != '']).size().to_string())
