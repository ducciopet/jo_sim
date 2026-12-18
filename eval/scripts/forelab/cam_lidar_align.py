#!/usr/bin/env python3
"""ForeLab (18/12/2026, user: the robot design changed for ForeLab, the clouds must be properly aligned): check of the
camera -> LiDAR extrinsic stored in the bag's /tf_static. Depth frames of the front D435 (compressedDepth) are
deprojected with the depth camera_info K, moved into the velodyne frame with tf_static, and compared with the nearest
VLP-16 scan (nearest-neighbour distance); then a point-to-point ICP (depth -> LiDAR, trimmed) estimates the correction.
Robot still (steady sequence) so no motion between the two sensors. Diagnostic only.
usage: cam_lidar_align.py <seq> <n frames> [--start-s S]"""
import io, sys, argparse
from pathlib import Path
import numpy as np
from PIL import Image
from rosbags.highlevel import AnyReader
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R
FL = Path(__file__).resolve().parents[3] / 'bags/forelab_loq'
a = argparse.ArgumentParser(); a.add_argument('seq'); a.add_argument('n', type=int); a.add_argument('--start-s', type=float, default=60)
a.add_argument('--every-s', type=float, default=20); A = a.parse_args()


def T(p, q):
    M = np.eye(4); M[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); M[:3, 3] = [p.x, p.y, p.z]; return M


tfs, K = {}, None
pairs = []
with AnyReader([FL / f'forelab_{A.seq}']) as r:
    t0 = r.start_time
    for c, t, raw in r.messages([c for c in r.connections if c.topic in ('/tf_static', '/front_camera/camera/depth/camera_info')]):
        m = r.deserialize(raw, c.msgtype)
        if c.topic == '/tf_static':
            for tr in m.transforms: tfs[tr.child_frame_id] = (tr.header.frame_id, T(tr.transform.translation, tr.transform.rotation))
        elif K is None: K = np.array(m.k).reshape(3, 3); dframe = m.header.frame_id
        if K is not None and 'velodyne' in tfs: break
    for k in range(A.n):
        ts = t0 + int((A.start_s + k * A.every_s) * 1e9)
        dep, scan = None, None
        for c, t, raw in r.messages([c for c in r.connections if c.topic in ('/front_camera/camera/depth/image_rect_raw/compressedDepth', '/velodyne_points')], start=ts, stop=ts + 3 * 10**8):
            m = r.deserialize(raw, c.msgtype)
            st = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
            if c.topic.endswith('compressedDepth') and dep is None: dep = (st, np.asarray(Image.open(io.BytesIO(bytes(m.data[12:])))).astype(np.float64) / 1000)
            if c.topic == '/velodyne_points' and scan is None:
                off = {f.name: f.offset for f in m.fields}
                b = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)
                xyz = np.stack([b[:, off[n]:off[n] + 4].copy().view('<f4')[:, 0] for n in 'xyz'], 1).astype(np.float64)
                scan = (st, xyz[np.isfinite(xyz).all(1) & (np.abs(xyz).sum(1) > 0)])
            if dep is not None and scan is not None: break
        pairs.append((dep, scan))


def chain(f, root='base_link'):
    M = np.eye(4)
    while f != root: p, Tp = tfs[f]; M, f = Tp @ M, p
    return M


T_v_d = np.linalg.inv(chain('velodyne')) @ chain(dframe)
print('depth frame', dframe, 'T_velodyne_depth (tf_static):\n', np.round(T_v_d, 4))
src_all, dst_all = [], []
for (td, d), (tl, l) in pairs:
    v, u = np.nonzero((d > 0.4) & (d < 6))
    z = d[v, u][::7]; u = u[::7]; v = v[::7]
    p = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z, np.ones_like(z)])
    src_all.append((T_v_d @ p)[:3].T); dst_all.append(l)
    print('pair dt_ms', (td - tl) / 1e6, 'depth pts', len(z), 'lidar pts', len(l))


def nn_stats(M):
    ds = []
    for s, dst in zip(src_all, dst_all):
        q = (M[:3, :3] @ s.T).T + M[:3, 3]; dd, _ = cKDTree(dst).query(q); ds.append(dd)
    dd = np.concatenate(ds); return np.median(dd), np.percentile(dd, 25)


print('tf_static: NN median / p25 [m]', np.round(nn_stats(np.eye(4)), 4))
M = np.eye(4)
for it in range(60):
    P, Q = [], []
    for s, dst in zip(src_all, dst_all):
        q = (M[:3, :3] @ s.T).T + M[:3, 3]; dd, j = cKDTree(dst).query(q)
        keep = dd < max(0.05, np.percentile(dd, 60)) * (1.0 if it > 10 else 3.0)
        P.append(q[keep]); Q.append(dst[j[keep]])
    P, Q = np.concatenate(P), np.concatenate(Q)
    mp, mq = P.mean(0), Q.mean(0); U, _, Vt = np.linalg.svd((P - mp).T @ (Q - mq))
    Rr = Vt.T @ U.T
    if np.linalg.det(Rr) < 0: Vt[-1] *= -1; Rr = Vt.T @ U.T
    D = np.eye(4); D[:3, :3] = Rr; D[:3, 3] = mq - Rr @ mp; M = D @ M
print('ICP correction (velodyne frame): rpy deg', np.round(R.from_matrix(M[:3, :3]).as_euler('xyz', degrees=True), 2), 't m', np.round(M[:3, 3], 3))
print('after ICP: NN median / p25 [m]', np.round(nn_stats(M), 4))
Tc = M @ T_v_d
print('corrected T_velodyne_depth:\n', np.round(Tc, 4))
np.save(sys.stdout.buffer if False else str(FL / f'cam_lidar_align_{A.seq}.npy'), Tc)
