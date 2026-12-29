#!/usr/bin/env python3
"""LiDAR against depth cameras on a LIVE recording (Marina di Pisa street, robot still, 28/12): how far apart are they in time, taking the LiDAR's instant as (A) the stamp of the scan or (B) the true instant of
the points on the object, stamp + the `time` field of the point (-99.5..0 ms, the stamp is the end of the turn)? Per moving agent and depth frame f: camera centroid - LiDAR centroid interpolated at f between the two
measures around it, along the agent's motion; e = tau v + c. tau > 0: the frame stamped f shows the LiDAR's scene labelled f + tau. Agents: automatic reference of the recording (moving people and vehicles).
Also the width of the instants inside one object and between objects of one scan. SHIFT = known error on the camera stamps [s]: tau must move by -SHIFT. Bootstrap over agents.
usage (ROS container): live_instants.py <bag .mcap> <odom bag> <reference csv>"""
import os, sys, cv2, numpy as np, pandas as pd, rosbag2_py as r
from multiprocessing import Pool
from depth_lag_yaw import reader, rot, mat, st, des, get_message
BAG, ODO, GT = sys.argv[1:4]; SH = float(os.environ.get('SHIFT', 0)); NS = 12
def init():
    global T0, TF, TR
    for _, m in reader(ODO, ['/odometry/filtered', '/odometry/local', '/glim_ros/odom_corrected', '/glim_ros/odom']): p = m.pose.pose; T0 = mat(p.orientation, p.position); break
    TF = {}; R = r.SequentialReader(); R.open(r.StorageOptions(uri=BAG, storage_id='mcap'), r.ConverterOptions('', '')); R.set_filter(r.StorageFilter(topics=['/tf_static'])); ty = get_message('tf2_msgs/msg/TFMessage')
    while R.has_next():
        for t in des(R.read_next()[1], ty).transforms: TF[t.child_frame_id] = (t.header.frame_id, mat(t.transform.rotation, t.transform.translation))
    g = pd.read_csv(GT); g = g[g.track_id != -1]; TR = {}
    for i, q in g.groupby('track_id'):
        q = q.sort_values('t_ns')
        if len(q) > 5: TR[i] = (q.t_ns.values * 1e-9, q[['x', 'y', 'z']].values, q[['l', 'w', 'h']].median().values, np.unwrap(q.yaw.values), str(q['class'].mode()[0]))
def chain(f):
    M = np.eye(4)
    while f in TF and f != 'base_link': M = TF[f][1] @ M; f = TF[f][0]
    assert f == 'base_link', f; return T0 @ M
def at(T, s):
    tt, p, sz, y, _ = T; j = np.searchsorted(tt, s)
    if j == 0 or j == len(tt) or tt[j] - tt[j-1] > .35: return None
    return np.array([np.interp(s, tt, p[:, k]) for k in range(3)]), sz, np.interp(s, tt, y)
def vel(T, s): a, b = at(T, s - .2), at(T, s + .2); return None if a is None or b is None else (b[0] - a[0])[:2] / .4
def crop(X, B, v):
    c, sz, _ = B; sp = np.linalg.norm(v); d = v / sp; q = X[:, :2] - c[:2]; u = q @ d; w = q @ np.array([-d[1], d[0]]); L = max(sz[0], sz[1]) / 2; m = .3 + .12 * sp
    z = (X[:, 2] > c[2] - sz[2] / 2 + .3) & (X[:, 2] < c[2] + sz[2] / 2 + .1); return z & (abs(u) < L + m) & (abs(w) < L + .3)
def seg(k):
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=BAG, storage_id='mcap'), r.ConverterOptions('', '')); md = R.get_metadata(); a0 = md.starting_time.nanoseconds; D = md.duration.nanoseconds; lo, hi = a0 + D * k // NS, a0 + D * (k + 1) // NS
    ty = {t.name: t.type for t in R.get_all_topics_and_types()}; cam = ['front', 'back']; dt = {f'/{c}_camera/camera/aligned_depth_to_color/image_raw/compressedDepth': c for c in cam}; ci = {f'/{c}_camera/camera/aligned_depth_to_color/camera_info': c for c in cam}
    R.set_filter(r.StorageFilter(topics=['/velodyne_points', *dt, *ci])); R.seek(lo); K = {}; fr = []; Lm = {}; W = []; ML = chain('velodyne')
    while R.has_next():
        tp, x, t = R.read_next()
        if t > hi: break
        if tp in ci:
            if ci[tp] not in K: m = des(x, get_message(ty[tp])); K[ci[tp]] = np.array(m.k)
            continue
        m = des(x, get_message(ty[tp])); s = st(m)
        if tp == '/velodyne_points':
            act = [(i, B, v) for i, T in TR.items() for B in [at(T, s)] if B is not None for v in [vel(T, s)] if v is not None and np.linalg.norm(v) > .5]
            if not act: continue
            q = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step); X = q[:, :12].copy().view(np.float32).astype(float); tm = q[:, 18:22].copy().view(np.float32)[:, 0]; X = X @ ML[:3, :3].T + ML[:3, 3]; al = []
            for i, B, v in act:
                j = crop(X, B, v)
                if j.sum() < 8: continue
                p = X[j, :2]; o = np.median(p, 0); Lm.setdefault(i, []).append((s, *o, np.median(tm[j]))); al.append(np.median(tm[j])); W.append((i, np.percentile(tm[j], 95) - np.percentile(tm[j], 5), np.linalg.norm(v)))
        else: 
            s += SH; act = [(i, B, v) for i, T in TR.items() for B in [at(T, s)] if B is not None for v in [vel(T, s)] if v is not None and np.linalg.norm(v) > .5 and np.linalg.norm(B[0][:2] - T0[:2, 3]) < 9]; c = dt[tp]
            if not act or c not in K: continue
            Z = cv2.imdecode(np.frombuffer(bytes(m.data)[12:], np.uint8), cv2.IMREAD_UNCHANGED)
            if Z is None: continue
            Z = Z[::3, ::3] / 1000.; f = K[c] / 3; vv, uu = np.nonzero((Z > .5) & (Z < 11)); z = Z[vv, uu]; A = chain(m.header.frame_id); X = np.stack([(uu - f[2]) * z / f[0], (vv - f[5]) * z / f[4], z], 1) @ A[:3, :3].T + A[:3, 3]; Ai = np.linalg.inv(A)
            for i, B, v in act:
                d = v / np.linalg.norm(v); L = max(B[1][:2]) / 2 + .25 + .1 * np.linalg.norm(v); e = [Ai @ np.r_[B[0][:2] + q * L * d, B[0][2], 1] for q in (-1, 1)]
                if any(q[2] < .4 or not 8 < f[0] * q[0] / q[2] + f[2] < Z.shape[1] - 8 for q in e): continue      # whole in the image
                j = crop(X, B, v)
                if j.sum() >= 60: fr.append((i, c, s, *np.median(X[j, :2], 0), *v))
    out = []
    for i, c, f, x, y, vx, vy in fr:
        l = np.array(Lm.get(i, []));
        if len(l) < 2: continue
        o = []; v = np.array([vx, vy]); sp = np.linalg.norm(v)
        for tt in (l[:, 0], l[:, 0] + l[:, 3]):
            n = np.searchsorted(tt, f)
            if n == 0 or n == len(tt) or not .02 < tt[n] - tt[n-1] < .25: break
            h = (f - tt[n-1]) / (tt[n] - tt[n-1]); o.append((np.array([x, y]) - l[n-1, 1:3] * (1 - h) - l[n, 1:3] * h) @ v / sp)
        if len(o) == 2: out.append((i, c, TR[i][4], sp, *o, float(np.median(l[:, 3])), np.sign(v @ np.array([1, 0]) or 1), np.sign(v[1] or 1)))
    return out, W
if __name__ == '__main__':
    init()
    with Pool(NS) as P: Q = P.map(seg, range(NS), chunksize=1)
    A = pd.DataFrame(sum([q[0] for q in Q], []), columns='id cam cls sp eA eB lt sx sy'.split()); W = pd.DataFrame(sum([q[1] for q in Q], []), columns='id w sp'.split())
    print(f'SHIFT {SH * 1e3:+.0f} ms | instants inside one object (5-95%): median {1e3 * W.w.median():.0f} ms, p90 {1e3 * W.w.quantile(.9):.0f}; motion in that time, cm: median {100 * (W.w * W.sp).median():.0f}, p90 {100 * (W.w * W.sp).quantile(.9):.0f}  ({len(W)} rows)')
    g = np.random.default_rng(0)
    def tau(q, k):      # along the motion: offset fixed in space (c . direction) + tau * speed, robust
        M = np.c_[q.sp, q.sx, q.sy]; y = q[k].to_numpy(); h = np.ones(len(y), bool)
        for _ in range(6): s = np.linalg.lstsq(M[h], y[h], rcond=None)[0]; e = np.abs(y - M @ s); h = e < 3 * 1.48 * np.median(e[h]) + 1e-6
        return 1e3 * s[0]
    for c in ('front', 'back'):
        for cl, q in [('all', A[A.cam == c])] + [(x, A[(A.cam == c) & (A.cls == x)]) for x in sorted(A.cls.unique())]:
            ids = q.id.unique()
            if len(ids) < 5 or len(q) < 40: print(c, cl, len(q), 'rows', len(ids), 'agents: too few'); continue
            by = {i: x for i, x in q.groupby('id')}; bs = np.array([[tau(z, k) for k in ('eA', 'eB')] for _ in range(200) for z in [pd.concat([by[i] for i in g.choice(ids, len(ids))])]]); b = np.percentile(bs, [2.5, 97.5], axis=0)
            print(f'{c:5s} {cl:8s} rows {len(q):5d} agents {len(ids):3d} speed median {q.sp.median():.1f} m/s, LiDAR points at stamp {1e3 * q['lt'].median():+.0f} ms | tau with the scan stamp {tau(q, "eA"):+5.0f} ms [{b[0, 0]:+.0f}, {b[1, 0]:+.0f}] | with the instant of the points {tau(q, "eB"):+5.0f} [{b[0, 1]:+.0f}, {b[1, 1]:+.0f}]')
