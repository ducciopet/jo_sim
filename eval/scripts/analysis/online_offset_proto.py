#!/usr/bin/env python3
"""Prototype of the on-line measure of a camera's time offset, on the clouds SINS itself has (recorded /sins/lidar/processed and /sins/<cam>/depth/processed, global frame), causal: only past frames (28/12).
Per camera frame while the robot turns faster than 5 deg/s: the yaw about the robot that lays the camera points best on the nearest scan (2 cells of 10 cm around); offset = slope of the yaw on the turn rate,
with a constant for the extrinsics, robust, over the frames seen so far. Printed at the end of the window and as soon as the standard error is under 10 ms (time in seconds, value).
usage (ROS container): online_offset_proto.py <run bag> ..."""
import sys, numpy as np
from multiprocessing import Pool
from depth_lag_yaw import reader, st, rot, pc
YA = np.radians(np.arange(-5, 5.01, .25)); C = .1
def fit(w, d):
    k = np.ones(len(w), bool)
    for _ in range(5):
        A = np.c_[w[k], np.ones(k.sum())]; s, *_ = np.linalg.lstsq(A, d[k], rcond=None); e = np.abs(d - s[0] * w - s[1]); k = e < 3 * 1.48 * np.median(e[k]) + np.radians(.1)
    A = np.c_[w[k], np.ones(k.sum())]; r = d[k] - A @ s; se = np.sqrt(np.linalg.inv(A.T @ A)[0, 0] * (r @ r) / max(1, k.sum() - 2)); return s[0], se
def one(b):
    od = [(st(m), m.pose.pose) for _, m in reader(b, ['/odometry/filtered'])]; od.sort(key=lambda x: x[0]); t = np.array([x[0] for x in od]); P = np.array([[p.position.x, p.position.y] for _, p in od]); y = np.unwrap([np.arctan2(*(lambda R: (R[1, 0], R[0, 0]))(rot(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))) for _, p in od])
    L = []; cl = lambda m: (lambda x: x[np.isfinite(x).all(1)])(pc.read_points_numpy(m, field_names=('x', 'y', 'z')))
    for _, m in reader(b, ['/sins/lidar/processed']): L.append((st(m), cl(m)))
    lt = np.array([x[0] for x in L]); o = []
    for cam in ('stereo', 'front'):
        W, D, first, n = [], [], None, 0
        for _, m in reader(b, [f'/sins/{cam}_camera/depth/processed']):
            f = st(m); n += 1; j = int(np.argmin(np.abs(lt - f)))
            if abs(lt[j] - f) > .06 or f < t[0] + .1 or f > t[-1] - .1: continue
            om = (np.interp(f + .1, t, y) - np.interp(f - .1, t, y)) / .2
            if abs(om) < np.radians(5): continue
            c = np.array([np.interp(f, t, P[:, k]) for k in (0, 1)]); X = cl(m); r = np.hypot(*(X[:, :2] - c).T); X = X[(r > 1) & (r < 9)]; Q = L[j][1]
            if len(X) < 80 or len(Q) < 80: continue
            X = X[np.linspace(0, len(X) - 1, min(len(X), 600)).astype(int)]; z = lambda a: np.floor(a / np.array([C, C, .3])).astype(np.int64); H = z(Q); K = set()
            key = lambda g: (g[:, 0] * 73856093) ^ (g[:, 1] * 19349663) ^ (g[:, 2] * 83492791)
            occ = np.unique(np.concatenate([key(H + np.array([i, k, 0])) for i in (-1, 0, 1) for k in (-1, 0, 1)])); core = np.unique(key(H)); s = []
            for a in YA:
                co, si = np.cos(a), np.sin(a); d = X[:, :2] - c; q = key(z(np.c_[co * d[:, 0] - si * d[:, 1] + c[0], si * d[:, 0] + co * d[:, 1] + c[1], X[:, 2]])); s.append(np.isin(q, occ).mean() + np.isin(q, core).mean())
            s = np.array(s); i = int(s.argmax())
            if i in (0, len(YA) - 1) or s[i] < .5 or s[i] - np.median(s) < .15: continue
            W.append(om); D.append(YA[i])
            if first is None and len(W) >= 20 and np.ptp(W) > .1:
                v, se = fit(np.array(W), np.array(D))
                if se < .01: first = (f - t[0], 1e3 * v)
        if len(W) >= 15: v, se = fit(np.array(W), np.array(D)); o.append(f'{b.split("scratch/")[1]:34s} {cam:6s} frames {n:4d} used {len(W):4d} | to add to the stamp {1e3 * v:+5.0f} ms +- {1e3 * se:.0f} | ready ' + (f'after {first[0]:.0f} s at {first[1]:+.0f}' if first else 'never'))
        else: o.append(f'{b.split("scratch/")[1]:34s} {cam:6s} used {len(W)}: too few')
    return o
if __name__ == '__main__':
    with Pool(6) as p:
        for x in p.imap(one, sys.argv[1:]): print('\n'.join(x), flush=True)
