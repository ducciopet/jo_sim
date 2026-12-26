"""Real time offset of a depth camera from the LiDAR, from the ANNOTATED MOVING agents (raw depth, raw scans): tau such that a frame stamped f shows the LiDAR's scene labelled f + tau.
Per agent and frame: camera centroid - LiDAR centroid (interpolated at f between the two scans around it), both in the annotated box + margin. Model: e = tau (v_agent - v_robot) + depth-scale k * range radial + a radial + c lateral
(depth and extrinsic errors do not depend on the speed). Bootstrap over agents. SHIFT = known error on the stamps [s]: tau must move by -SHIFT.
usage (ROS container): depth_lag_agents.py <coda_windows dir> <front|stereo> <window> ..."""
import sys, os, cv2, numpy as np, pandas as pd
from multiprocessing import Pool
from depth_lag_yaw import reader, rot, mat, st, pc
SH = float(os.environ.get('SHIFT', 0)); STEP = int(os.environ.get('STEP', 1))
def one(a):
    D, cam, w = a; b = f'{D}/coda{w}'; S = b if cam == 'front' else b + ('_stereo_tc' if w.startswith('10_') else '_stereo'); n = f'{cam}_camera'; tf = {}
    for p in {b, S}:
        for _, m in reader(p, ['/tf_static']):
            for t in m.transforms: tf[t.child_frame_id] = (t.header.frame_id, mat(t.transform.rotation, t.transform.translation))
    def chain(f):
        M = np.eye(4)
        while f in tf and f != 'base_link': M = tf[f][1] @ M; f = tf[f][0]
        return M
    od = [(st(m), m.pose.pose) for _, m in reader(b + '_odom', ['/odometry/filtered'])]; t = np.array([x[0] for x in od])
    P = np.array([[x[1].position.x, x[1].position.y, x[1].position.z] for x in od]); Q = np.array([[x[1].orientation.x, x[1].orientation.y, x[1].orientation.z, x[1].orientation.w] for x in od])
    for i in range(1, len(Q)):
        if Q[i] @ Q[i-1] < 0: Q[i] *= -1
    def pose(s):
        q = np.array([np.interp(s, t, Q[:, k]) for k in range(4)]); q /= np.linalg.norm(q); M = np.eye(4); M[:3, :3] = rot(*q); M[:3, 3] = [np.interp(s, t, P[:, k]) for k in range(3)]; return M
    G = pd.read_csv(b + '_gt.csv'); tr = {}
    for i, q in G.groupby('track_id'):
        q = q.sort_values('t_ns'); tt = q.t_ns.values * 1e-9
        if len(q) >= 4 and i >= 0: tr[i] = (tt, q[['x', 'y', 'z']].values, q[['l', 'w', 'h']].values.mean(0), np.unwrap(q.yaw.values))
    def at(T, s):
        tt, p, sz, y = T; j = np.searchsorted(tt, s)
        if j == 0 or j == len(tt) or tt[j] - tt[j-1] > .45: return None
        return np.array([np.interp(s, tt, p[:, k]) for k in range(3)]), sz, np.interp(s, tt, y)
    def cen(X, B, m=.3):
        c, sz, a = B; q = X - c; k = (abs(q[:, 0]) < 3) & (abs(q[:, 1]) < 3); q = q[k]; X = X[k]; u = q[:, 0] * np.cos(a) + q[:, 1] * np.sin(a); v = -q[:, 0] * np.sin(a) + q[:, 1] * np.cos(a); z = (q[:, 2] > -sz[2] / 2 + .35) & (q[:, 2] < sz[2] / 2 + .1)
        k = z & (abs(u) < sz[0] / 2 + m) & (abs(v) < sz[1] / 2 + m); wide = z & (abs(u) < sz[0] / 2 + m + .3) & (abs(v) < sz[1] / 2 + m + .3)
        return None if k.sum() < 12 or wide.sum() > 1.3 * k.sum() else np.median(X[k][:, :2], 0)
    sc = []
    for _, m in reader(b, ['/velodyne_points']):
        x = pc.read_points_numpy(m, field_names=('x', 'y', 'z')); x = x[np.isfinite(x).all(1)]; r = np.linalg.norm(x, axis=1); x = x[(r > .8) & (r < 13)]; s = st(m); M = pose(s) @ chain(m.header.frame_id); X = x @ M[:3, :3].T + M[:3, 3]
        sc.append((s, {i: cen(X, B) for i, B in ((i, at(T, s)) for i, T in tr.items()) if B is not None and np.linalg.norm(B[0][:2] - M[:2, 3]) < 12}))
    lt = np.array([s for s, _ in sc])
    def frames():
        if cam == 'front':
            K = None
            for tp, m in reader(S, [f'/{n}/camera/depth/camera_info', f'/{n}/camera/depth/image_rect_raw']):
                if tp.endswith('info'): K = np.array(m.k).reshape(3, 3)
                elif K is not None: yield st(m), np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)[::3, ::3] / 1000., np.array([K[0, 0] / 3, K[1, 1] / 3, K[0, 2] / 3, K[1, 2] / 3]), m.header.frame_id
        else:
            sg = cv2.StereoSGBM_create(minDisparity=0, numDisparities=96, blockSize=5, P1=200, P2=800, uniquenessRatio=10, speckleWindowSize=100, speckleRange=2, disp12MaxDiff=1, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY); K = B = None; L = {}; R = {}; c = 0
            for tp, m in reader(S, [f'/{n}/camera/color/image_raw', f'/{n}/right/image_raw', f'/{n}/camera/color/camera_info', f'/{n}/right/camera_info']):
                if tp.endswith('color/camera_info'): K = np.array(m.k).reshape(3, 3); continue
                if tp.endswith('right/camera_info'): B = -m.p[3] / m.p[0]; continue
                (L if 'color' in tp else R)[st(m)] = m
                for k in list(set(L) & set(R)):
                    if K is None or not B: continue
                    l, q = L.pop(k), R.pop(k); c += 1
                    if c % STEP: continue
                    h = lambda g: cv2.resize(g, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
                    d = sg.compute(h(cv2.cvtColor(np.frombuffer(l.data, np.uint8).reshape(l.height, l.width, -1), cv2.COLOR_RGB2GRAY)), h(np.frombuffer(q.data, np.uint8).reshape(q.height, q.width))).astype(np.float32) / 16
                    yield k, np.where(d > .5, K[0, 0] * .5 * B / np.maximum(d, .5), 0)[::2, ::2], np.array([K[0, 0] / 4, K[1, 1] / 4, K[0, 2] / 4, K[1, 2] / 4]), l.header.frame_id
    out = []
    for f, Z, k, fr in frames():
        f += SH; j = np.searchsorted(lt, f)
        if j == 0 or j == len(lt) or lt[j] - lt[j-1] > .15: continue
        M = pose(f); pe = M[:2, 3]; ve = (np.array([np.interp(f + .1, t, P[:, q]) - np.interp(f - .1, t, P[:, q]) for q in (0, 1)])) / .2; h = (f - lt[j-1]) / (lt[j] - lt[j-1]); X = None
        for i, T in tr.items():
            l0, l1 = sc[j-1][1].get(i), sc[j][1].get(i); B = at(T, f)
            if l0 is None or l1 is None or B is None: continue
            if X is None:
                v, u = np.nonzero((Z > .6) & (Z < 12)); z = Z[v, u]; X = np.stack([(u - k[2]) * z / k[0], (v - k[3]) * z / k[1], z], 1); A = M @ chain(fr); X = X @ A[:3, :3].T + A[:3, 3]
            c = cen(X, B)
            if c is None: continue
            a0, a1 = at(T, f - .2), at(T, f + .2)
            if a0 is None or a1 is None: continue
            va = (a1[0] - a0[0])[:2] / .4; e = c - (l0 * (1 - h) + l1 * h); rad = B[0][:2] - pe; rg = np.linalg.norm(rad); rad /= rg; out.append((w + str(i), *e, *va, *ve, *rad, rg))
    return out
if __name__ == '__main__':
    D, cam, W = sys.argv[1], sys.argv[2], sys.argv[3:]
    with Pool(int(os.environ.get('NP', 4))) as P: res = P.map(one, [(D, cam, w) for w in W], chunksize=1)
    def fit(x):
        e = x[:, :2]; r = x[:, 6:8]; la = np.stack([-r[:, 1], r[:, 0]], 1); M = np.stack([(x[:, 2:4] - x[:, 4:6]).ravel(), (r * x[:, 8:9]).ravel(), r.ravel(), la.ravel()], 1); y = e.ravel(); h = np.ones(len(y), bool)
        for _ in range(5): s = np.linalg.lstsq(M[h], y[h], rcond=None)[0]; q = abs(y - M @ s); h = q < 3 * 1.48 * np.median(q[h]) + 1e-6
        return s
    for q in sorted({w.split('_')[0] for w in W}) + ['all']:
        v = [y for w, x in zip(W, res) if q in ('all', w.split('_')[0]) for y in x]
        if len(v) < 40: print(cam, q, len(v), 'pairs: too few'); continue
        ids = np.array([y[0] for y in v]); x = np.array([y[1:] for y in v], float); s = fit(x); u = np.unique(ids); g = np.random.default_rng(0)
        bs = [fit(x[np.concatenate([np.flatnonzero(ids == k) for k in g.choice(u, len(u))])])[0] for _ in range(300)]
        print('%-6s seq %-3s pairs %5d, moving %4d, agents %3d | tau %+5.0f ms  95%% [%+.0f, %+.0f] | depth scale %+.1f%%, radial %+.0f cm, lateral %+.0f cm' % (cam, q, len(v), int((np.linalg.norm(x[:, 2:4], axis=1) > .5).sum()), len(u), 1e3 * s[0], *(1e3 * np.percentile(bs, [2.5, 97.5])), 100 * s[1], 100 * s[2], 100 * s[3]))
