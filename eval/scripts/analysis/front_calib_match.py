#!/usr/bin/env python3
"""Calibration of CODa's front camera from the images alone (29/12): SIFT points matched between the front and the stereo left image (whose calibration agrees with the LiDAR, front_calib_check.py), 3D position from the stereo pair, reprojection into the front image. No YOLO, no annotations, no ZED depth.
Pairs <= 60 ms apart, robot slower than 0.15 m/s and 2 deg/s where there are enough, else the slowest. Models: as calibrated | pose of the camera free | pose, focal lengths and centre free. The fit uses half of the pairs, the error is read on the other half.
usage (evaluation container): front_calib_match.py <windows dir> <runs dir CR> <window> [...]"""
import sys, numpy as np, cv2; from multiprocessing import Pool; import front_calib_check as F; from front_calib_check import msgs, img, Image, CameraInfo, read, chain
D, R = sys.argv[1:3]
def job(w):
    b = f'{D}/coda{w}'; bs = b + ('_stereo_tc' if w.startswith('10') else '_stereo'); st, odm, _, _ = read(f'{R}/{w}_r1/CR_v2_coda{w}'); ot = np.array([x[0] for x in odm]); p = np.array([x[1][:3, 3] for x in odm]); yaw = np.unwrap([np.arctan2(x[1][1, 0], x[1][0, 0]) for x in odm])
    ci = lambda bb, c: next(iter(msgs(bb, c, CameraInfo, lambda k: k == 1).values())); a = ci(b, '/front_camera/camera/color/camera_info'); s = ci(bs, '/stereo_camera/camera/color/camera_info'); Kf = np.array(a.k).reshape(3, 3); Ks = np.array(s.k).reshape(3, 3)
    A = msgs(b, '/front_camera/camera/color/image_raw', Image, lambda k: k % 4 == 0); L = msgs(bs, '/stereo_camera/camera/color/image_raw', Image); Q = msgs(bs, '/stereo_camera/right/image_raw', Image); tl = np.array(sorted(L)); C = []
    for t in A:
        u = tl[np.argmin(np.abs(tl - t))]; e = t / 1e9; v = np.linalg.norm([np.interp(e + .15, ot, p[:, i]) - np.interp(e - .15, ot, p[:, i]) for i in range(3)]) / .3; r = abs(np.interp(e + .15, ot, yaw) - np.interp(e - .15, ot, yaw)) / .3
        if abs(u - t) <= 6e7 and u in Q: C.append((v + 5 * r, t, u, v))
    C = sorted(C)[:24]; C.sort(key=lambda x: x[1]); sf = cv2.SIFT_create(5000); G = lambda m: img(m) if img(m).ndim == 2 else cv2.cvtColor(img(m), cv2.COLOR_RGB2GRAY); sg = cv2.StereoSGBM_create(0, 128, 5, 200, 800, 1, 0, 10, 100, 2); kd = 1 / F.STEREO_K[w] if w in getattr(F, 'STEREO_K', {}) else None; X = []; E0 = np.linalg.inv(chain(st, 'front_camera_color_optical_frame')) @ chain(st, 'stereo_camera_color_optical_frame')
    fB = -Q[C[0][2]].width * 0 + KD[w]
    for n, (_, t, u, _) in enumerate(C):
        g, l = G(A[t]), G(L[u]); d = sg.compute(l, G(Q[u])).astype(float) / 16; k1, f1 = sf.detectAndCompute(g, None); k2, f2 = sf.detectAndCompute(l, None); m = [x[0] for x in cv2.BFMatcher().knnMatch(f1, f2, 2) if len(x) == 2 and x[0].distance < .75 * x[1].distance]
        for x in m:
            q = k2[x.trainIdx].pt; z = d[int(q[1]), int(q[0])]
            if z > 3: Z = fB / z; X.append((n, *k1[x.queryIdx].pt, (q[0] - Ks[0, 2]) * Z / Ks[0, 0], (q[1] - Ks[1, 2]) * Z / Ks[1, 1], Z))
    X = np.array(X); ev = X[:, 0] % 2 == 0; P3, P2 = X[:, 3:].astype(np.float64), X[:, 1:3].astype(np.float64)
    r0, _ = cv2.Rodrigues(E0[:3, :3]); t0 = E0[:3, 3].copy().reshape(3, 1); pr = lambda r, t, K, I: cv2.projectPoints(P3[I], r, t, K, None)[0][:, 0]
    def show(n, r, t, K, I): e = P2[I] - pr(r, t, K, I); return f'   {n}: error median {np.median(np.hypot(*e.T)):.1f} px, median (dx, dy) = ({np.median(e[:, 0]):.1f}, {np.median(e[:, 1]):.1f}), within 5 px {np.mean(np.hypot(*e.T) < 5):.0%}'
    o = [f'{w}: {len(C)} pairs, speed up to {max(c[3] for c in C):.2f} m/s, image {a.width}x{a.height}, {len(X)} matches; K file {np.round([Kf[0,0], Kf[1,1], Kf[0,2], Kf[1,2]], 1)}', show('as calibrated', r0, t0, Kf, ~ev)]; T = np.nonzero(ev)[0]
    ok, r1, t1, inl = cv2.solvePnPRansac(P3[T], P2[T], Kf, None, iterationsCount=5000, reprojectionError=6.); o.append(show('camera pose free', r1, t1, Kf, ~ev))
    best = None      # focal search with PnP, then all free on the inliers
    for f in np.arange(400, 1101, 25):
        for c in ((480, 270), (Kf[0, 2], Kf[1, 2])):
            K = np.array([[f, 0, c[0]], [0, f, c[1]], [0, 0, 1.]]); ok, r, t, inl = cv2.solvePnPRansac(P3[T], P2[T], K, None, iterationsCount=1500, reprojectionError=5.)
            if ok and (best is None or len(inl) > best[0]): best = (len(inl), K, r, t, T[inl[:, 0]])
    _, K, r, t, I = best
    for _ in range(4):
        e, K, _, rv, tv = cv2.calibrateCamera([P3[I].astype(np.float32)], [P2[I].astype(np.float32)], (a.width, a.height), K.copy(), None, flags=cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3); r, t = rv[0], tv[0]; I = T[np.hypot(*(P2[T] - pr(r, t, K, T)).T) < 4]
    M = cv2.Rodrigues(r)[0]; dR = M @ E0[:3, :3].T; o.append(show('pose, focal and centre free', r, t, K, ~ev)); o.append(f'      K {np.round([K[0,0], K[1,1], K[0,2], K[1,2]], 1)} from {len(I)} matches; camera moved by {np.round(-M.T @ t.ravel() + E0[:3, :3].T @ E0[:3, 3], 3)} m (stereo axes) and turned by {np.degrees(np.linalg.norm(cv2.Rodrigues(dR)[0])):.1f} deg'); return '\n'.join(o)
KD = {}
def kd(w):              # focal x baseline of the stereo pair, from disparity against LiDAR
    import re; s = F.job(f'{w}:stereo'); return w, float(s.split('KD=')[1].split()[0])
if __name__ == '__main__':
    W = sys.argv[3:]
    with Pool(6) as p: KD.update(p.map(kd, W))
    print({k: round(v, 1) for k, v in KD.items()})
    with Pool(6) as p:
        for x in p.imap(job, W): print(x, flush=True)
