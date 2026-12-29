#!/usr/bin/env python3
"""Is the camera where its calibration says? Depth image against LiDAR, no YOLO and no annotations (29/12). LiDAR points of the nearest scan go to the image with the run's pose at both instants; the depth of the pixel must be the depth of the point.
Cost = mean of min(|depth / LiDAR depth - 1|, 0.15) on points 3-25 m. Fitted: a rotation of the camera (pitch, yaw, roll) alone, then with focal length and centre too. Pairs <= 60 ms apart, robot turning < 3 deg/s; two halves of the pairs fitted apart = repeatability.
front: ZED depth. stereo: disparity made here from left and right image (SGBM), depth = k / disparity with k fitted.   usage (evaluation container): front_calib_check.py <windows dir> <runs dir CR> <window:cam> [...]"""
import sys, numpy as np, cv2, rosbag2_py as rb; from multiprocessing import Pool; from pathlib import Path
J = Path(__file__).resolve().parents[3]; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/diagnostics/dpd_study')]; D, R = sys.argv[1:3]
from cam_funnel import CAMS, chain, read; from scipy.optimize import minimize; from scipy.spatial.transform import Rotation as Ro
from rclpy.serialization import deserialize_message as de; from sensor_msgs.msg import Image, PointCloud2, CameraInfo
ns = lambda h: h.stamp.sec * 10**9 + h.stamp.nanosec
def msgs(b, tp, ty, pick=None):
    r = rb.SequentialReader(); r.open(rb.StorageOptions(uri=b, storage_id='mcap'), rb.ConverterOptions('', '')); r.set_filter(rb.StorageFilter(topics=[tp])); o = {}; k = 0
    while r.has_next():
        _, x, _ = r.read_next(); k += 1
        if pick is None or pick(k): m = de(x, ty); o[ns(m.header)] = m
    return o
def img(m): e = {'16UC1': np.uint16, '32FC1': np.float32}.get(m.encoding, np.uint8); c = 3 if '8' in m.encoding and 'rgb' in m.encoding or 'bgr' in m.encoding else 1; a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * c * e().itemsize].copy().view(e); return a.reshape(m.height, m.width, c) if c > 1 else a.reshape(m.height, m.width)
def scans(b, want):       # scans nearest to the wanted stamps
    r = rb.SequentialReader(); r.open(rb.StorageOptions(uri=b, storage_id='mcap'), rb.ConverterOptions('', '')); r.set_filter(rb.StorageFilter(topics=['/velodyne_points'])); o = {}
    while r.has_next():
        _, x, _ = r.read_next(); s = int.from_bytes(x[4:8], 'little') * 10**9 + int.from_bytes(x[8:12], 'little')
        if np.min(np.abs(want - s)) <= 6e7: m = de(x, PointCloud2); a = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step); o[s] = a[:, :12].copy().view(np.float32).astype(float)
    return o
def job(j):
    w, c = j.split(':'); cam = c + '_camera'; fr = c == 'front'; b = f'{D}/coda{w}'; bs = b if fr else b + ('_stereo_tc' if w.startswith('10') else '_stereo'); st, odm, _, _ = read(f'{R}/{w}_r1/CR_v2_coda{w}'); ot = np.array([x[0] for x in odm]); yaw = np.unwrap([np.arctan2(x[1][1, 0], x[1][0, 0]) for x in odm])
    Tc = chain(st, f'{cam}_color_optical_frame'); Tl = chain(st, 'velodyne'); ki = next(iter(msgs(bs, f'/{cam}/camera/color/camera_info', CameraInfo, lambda k: k == 1).values())); K = np.array([ki.k[0], ki.k[4], ki.k[2], ki.k[5]]); step = 6
    if fr: Z = {t: img(m) * (.001 if m.encoding == '16UC1' else 1.) for t, m in msgs(bs, f'/{cam}/camera/depth/image_rect_raw', Image, lambda k: k % step == 0).items()}
    else:
        L = msgs(bs, f'/{cam}/camera/color/image_raw', Image, lambda k: k % step == 0); Q = msgs(bs, f'/{cam}/right/image_raw', Image, lambda k: k % step == 0); sg = cv2.StereoSGBM_create(0, 128, 5, 200, 800, 1, 0, 10, 100, 2); g = lambda m: img(m) if img(m).ndim == 2 else cv2.cvtColor(img(m), cv2.COLOR_RGB2GRAY); Z = {}
        for t in L:
            if t in Q: d = sg.compute(g(L[t]), g(Q[t])).astype(float) / 16; Z[t] = np.where(d > 1, 1 / np.maximum(d, 1), 0)
    T = np.array(sorted(Z)); T = T[(np.abs(np.interp(T / 1e9 + .1, ot, yaw) - np.interp(T / 1e9 - .1, ot, yaw)) / .2 < np.radians(3))]; P = scans(b, T); pt = np.array(sorted(P)); pose = lambda t: odm[int(np.argmin(np.abs(ot - t / 1e9)))][1]; X = []; rng = np.random.default_rng(0)
    for t in T:
        s = pt[np.argmin(np.abs(pt - t))]
        if abs(s - t) > 6e7: continue
        q = P[s]; q = q[np.isfinite(q).all(1)]; q = (np.linalg.inv(pose(t) @ Tc) @ pose(s) @ Tl @ np.c_[q, np.ones(len(q))].T).T[:, :3]; q = q[(q[:, 2] > 3) & (q[:, 2] < 25) & (np.abs(q[:, 0]) < 1.2 * q[:, 2]) & (np.abs(q[:, 1]) < 1. * q[:, 2])]; X.append((t, q[rng.permutation(len(q))[:3000]]))
    H, W = next(iter(Z.values())).shape; k0 = 1.
    def cost(p, S, full=False, k=1.):
        M = Ro.from_euler('xyz', p[:3], degrees=True).as_matrix(); f = K * [p[3], p[3], 1, 1] + [0, 0, p[4] * 10, p[5] * 10] if len(p) > 3 else K; e = []; r = []
        for t, q in S:
            y = q @ M.T; u = f[0] * y[:, 0] / y[:, 2] + f[2]; v = f[1] * y[:, 1] / y[:, 2] + f[3]; o = (u >= 1) & (u < W - 1) & (v >= 1) & (v < H - 1); z = Z[t][v[o].astype(int), u[o].astype(int)]; g = np.isfinite(z) & (z > 0); r.append(z[g] / y[o, 2][g]); 
        r = np.concatenate(r); return r if full else np.minimum(np.abs(r * k - 1), .15).mean() + .02 * max(0, 1 - len(r) / N)
    N = 1; N = len(cost([0, 0, 0], X, True)); k0 = 1 / np.median(cost([0, 0, 0], X, True))
    def fit(S, full):
        k = k0; p = np.zeros(3)
        for _ in range(2):
            B = min(((cost([a, y, p[2]], S, k=k), a, y) for a in np.arange(-4, 4.1, .5) for y in np.arange(-3, 3.1, .75))); p = minimize(cost, [B[1], B[2], p[2]], (S, False, k), 'Nelder-Mead', options=dict(initial_simplex=np.array([[B[1], B[2], p[2]]] * 4) + np.vstack([np.zeros(3), .3 * np.eye(3)]), maxiter=90)).x; k = 1 / np.median(cost(p, S, True))
        if full: p = minimize(cost, [*p, 1, 0, 0], (S, False, k), 'Nelder-Mead', options=dict(initial_simplex=np.array([[*p, 1, 0, 0]] * 7) + np.vstack([np.zeros(6), np.diag([.5, .5, .3, .03, 1, 1])]), maxiter=350)).x
        return p, cost(p, S, k=k), k
    S = X[::max(1, len(X) // 24)]; a = fit(S, False); h1 = fit(X[:len(X) // 2][::max(1, len(X) // 24)], False)[0]; h2 = fit(X[len(X) // 2:][::max(1, len(X) // 24)], False)[0]; fu = fit(S, True); r1 = lambda x: np.round(x, 2).tolist()
    return f'{w} {c}: KD={a[2]:.3f} pairs {len(X)} (fit on {len(S)}), K {r1(K)}, as calibrated: cost {cost([0, 0, 0], S, k=k0):.4f} median depth ratio {1 / k0:.3f}\n   rotation (pitch yaw roll deg) {r1(a[0])} cost {a[1]:.4f} | halves {r1(h1)} {r1(h2)}  -> pitch = {K[1] * np.tan(np.radians(a[0][0])):.0f} px\n   with focal x, centre x10 px: {r1(fu[0])} cost {fu[1]:.4f}'
if __name__ == '__main__':
    with Pool(6) as p:
        for x in p.imap(job, sys.argv[3:]): print(x, flush=True)
