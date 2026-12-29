#!/usr/bin/env python3
"""One front camera for all of CODa's windows (29/12): focal lengths, centre and pose on the robot, plus the time offset of the front images in each window, from the matches of front_calib_match.py (front image <-> stereo image, 3D from the stereo pair). Fit on some windows; on the others only the time offset is fitted, on half of the pairs, and the error read on the rest.
usage (evaluation container): front_calib_joint.py <windows dir> <runs dir CR> <out yaml> <fit windows, comma> <check windows, comma>"""
import sys, numpy as np, cv2; from multiprocessing import Pool; import front_calib_check as F; from front_calib_check import msgs, img, Image, CameraInfo, read, chain; from scipy.optimize import least_squares; from scipy.spatial.transform import Rotation as Ro, Slerp
D, R, OUT = sys.argv[1:4]; FIT, CHK = sys.argv[4].split(','), sys.argv[5].split(',')
def data(w):
    fB = float(F.job(f'{w}:stereo').split('KD=')[1].split()[0]); b = f'{D}/coda{w}'; bs = b + ('_stereo_tc' if w.startswith('10') else '_stereo'); st, odm, _, _ = read(f'{R}/{w}_r1/CR_v2_coda{w}'); t00 = np.floor(odm[0][0]); ot = np.array([x[0] for x in odm]) - t00; Tv = chain(st, 'velodyne'); T = np.array([x[1] @ Tv for x in odm]); iv = np.linalg.inv(Tv)      # poses of the LiDAR; times from the window's start (a unix time leaves no digits for the derivative)
    ci = lambda bb, c: next(iter(msgs(bb, c, CameraInfo, lambda k: k == 1).values())); Kf = np.array(ci(b, '/front_camera/camera/color/camera_info').k).reshape(3, 3); Ks = np.array(ci(bs, '/stereo_camera/camera/color/camera_info').k).reshape(3, 3)
    A = msgs(b, '/front_camera/camera/color/image_raw', Image, lambda k: k % 7 == 3); L = msgs(bs, '/stereo_camera/camera/color/image_raw', Image); Q = msgs(bs, '/stereo_camera/right/image_raw', Image); tl = np.array(sorted(L)); C = []
    for t in sorted(A):
        u = tl[np.argmin(np.abs(tl - t))]
        if abs(u - t) <= 6e7 and u in Q: C.append((t, u))
    C = C[::max(1, len(C) // 36)]; sf = cv2.SIFT_create(4000); G = lambda m: img(m) if img(m).ndim == 2 else cv2.cvtColor(img(m), cv2.COLOR_RGB2GRAY); sg = cv2.StereoSGBM_create(0, 128, 5, 200, 800, 1, 0, 10, 100, 2); X = []
    for n, (t, u) in enumerate(C):
        l = G(L[u]); d = sg.compute(l, G(Q[u])).astype(float) / 16; k1, f1 = sf.detectAndCompute(G(A[t]), None); k2, f2 = sf.detectAndCompute(l, None); M = []
        for x in cv2.BFMatcher().knnMatch(f1, f2, 2):
            if len(x) < 2 or x[0].distance > .7 * x[1].distance: continue
            q = k2[x[0].trainIdx].pt; z = d[int(q[1]), int(q[0])]
            if z > 6: Z = fB / z; M.append((n, *k1[x[0].queryIdx].pt, (q[0] - Ks[0, 2]) * Z / Ks[0, 0], (q[1] - Ks[1, 2]) * Z / Ks[1, 1], Z, t / 1e9 - t00, u / 1e9 - t00))
        if len(M) < 12: continue
        M = np.array(M); _, ok = cv2.findFundamentalMat(M[:, 1:3], np.c_[M[:, 3] / M[:, 5], M[:, 4] / M[:, 5]] * 700, cv2.FM_RANSAC, 2.5)     # wrong matches out, no calibration used
        if ok is not None: M = M[ok[:, 0] > 0]; X.append(M[np.random.default_rng(0).permutation(len(M))[:150]])
    X = np.concatenate(X); Ts = iv @ chain(st, 'stereo_camera_color_optical_frame'); W = np.empty((len(X), 3))
    for u in np.unique(X[:, 7]): g = X[:, 7] == u; W[g] = (pose(ot, T, u) @ Ts @ np.c_[X[g, 3:6], np.ones(g.sum())].T).T[:, :3]
    return dict(w=w, X=X, W=W, ot=ot, T=T, K=Kf, Tc=iv @ chain(st, 'front_camera_color_optical_frame'))
def pose(ot, T, t):
    i = int(np.clip(np.searchsorted(ot, t) - 1, 0, len(ot) - 2)); a = (t - ot[i]) / (ot[i + 1] - ot[i]); P = np.eye(4); P[:3, 3] = (1 - a) * T[i][:3, 3] + a * T[i + 1][:3, 3]; P[:3, :3] = T[i][:3, :3] @ Ro.from_rotvec(a * Ro.from_matrix(T[i][:3, :3].T @ T[i + 1][:3, :3]).as_rotvec()).as_matrix(); return P
def res(c, dt, d, I=None):       # c = fx fy cx cy, rotvec (3), position (3) of the camera on the LiDAR
    X = d['X'] if I is None else d['X'][I]; W = d['W'] if I is None else d['W'][I]; B = np.eye(4); B[:3, :3] = Ro.from_rotvec(c[4:7]).as_matrix(); B[:3, 3] = c[7:10]; o = np.empty((len(X), 2))
    for t in np.unique(X[:, 6]):
        g = X[:, 6] == t; y = (np.linalg.inv(pose(d['ot'], d['T'], t + dt) @ B) @ np.c_[W[g], np.ones(g.sum())].T)[:3]; z = np.maximum(y[2], .1); o[g] = X[g, 1:3] - np.c_[c[0] * y[0] / z + c[2], c[1] * y[1] / z + c[3]]
    return o
vec = lambda K, T: np.r_[K[0, 0], K[1, 1], K[0, 2], K[1, 2], Ro.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]]
SC = np.r_[[10] * 4, [.02] * 3, [.05] * 3]     # one unit of each unknown
def fit(ds, c0):
    f = lambda p: np.concatenate([res(p[:10] * SC, p[10 + i] * .1, d).ravel() for i, d in enumerate(ds)]); c = c0
    x = np.r_[c0 / SC, np.zeros(len(ds))]
    for loss, fs in (('soft_l1', 20.), ('soft_l1', 5.), ('cauchy', 2.)): x = least_squares(f, x, loss=loss, f_scale=fs, diff_step=1e-5, x_scale='jac', max_nfev=40).x
    return x[:10] * SC, x[10:] * .1
def check(a):
    c, d = a; n = d['X'][:, 0]; ev = np.nonzero(n % 2 == 0)[0]; od = np.nonzero(n % 2 == 1)[0]; dt = min(np.arange(-.3, .301, .02), key=lambda x: np.minimum(np.hypot(*res(c, x, d, ev).T), 10).mean()); e = np.hypot(*res(c, dt, d, od).T); return dt, np.median(e), np.mean(e < 5), np.median(np.hypot(*res(vec(d['K'], d['Tc']), 0, d, od).T))
if __name__ == '__main__':
    with Pool(8) as p: Z = dict(zip(FIT + CHK, p.map(data, FIT + CHK, chunksize=1)))
    c0 = vec(Z[FIT[0]]['K'], Z[FIT[0]]['Tc']); print('same calibration file in all windows:', all(np.allclose(vec(d['K'], d['Tc'])[:4], c0[:4]) for d in Z.values()), '| pose differs by (m)', round(max(np.linalg.norm(vec(d['K'], d['Tc'])[7:] - c0[7:]) for d in Z.values()), 3)); start = c0.copy(); start[:4] = 547, 547, 495, 271
    B0 = Ro.from_rotvec(c0[4:7]); start[4:7] = (B0 * Ro.from_euler('xyz', [-9.0, 0, 0], degrees=True)).as_rotvec(); A = [(FIT, 'all fit windows')] + [([w for w in FIT if w != x], f'without {x}') for x in FIT]
    s2 = c0.copy(); s2[:4] = start[:4]; s2[4:7] = (B0 * Ro.from_euler('xyz', [9.0, 0, 0], degrees=True)).as_rotvec(); start = min((start, s2), key=lambda c: np.median(np.abs(np.concatenate([res(c, 0, Z[w]) for w in FIT]))))
    with Pool(5) as p: S = p.starmap(fit, [([Z[w] for w in W], start) for W, _ in A])
    for (W, n), (c, dt) in zip(A, S): print(f'{n:18s} fx fy cx cy {np.round(c[:4], 1)}  position on the LiDAR {np.round(c[7:], 3)}  turned from the file {np.degrees((B0.inv() * Ro.from_rotvec(c[4:7])).magnitude()):.2f} deg  offsets ms', dict(zip(W, (1e3 * dt).round().astype(int).tolist())))
    c = S[0][0]
    with Pool(8) as p: K = p.map(check, [(c, Z[w]) for w in FIT + CHK])
    for w, k in zip(FIT + CHK, K): print(f'  {w} {"fit  " if w in FIT else "CHECK"} offset {1e3 * k[0]:.0f} ms, error median {k[1]:.1f} px ({k[2]:.0%} within 5 px); file {k[3]:.1f} px')
    B = np.eye(4); B[:3, :3] = Ro.from_rotvec(c[4:7]).as_matrix(); B[:3, 3] = c[7:]; V = B
    open(OUT, 'w').write('# front camera of CODa from the images (front_calib_joint.py); velodyne_T_camera 4x4 row by row, optical frame\n' + f'K: {[round(float(x), 2) for x in c[:4]]}\nvelodyne_T_camera: {[round(float(x), 6) for x in V.ravel()]}\nfit_windows: {FIT}\n'); print(open(OUT).read())
