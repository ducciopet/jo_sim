"""Time offset of a colour camera from the ROBOT POSE, from the rotation seen in the images (tracked corners, median change of bearing) against the odometry's yaw: tau such that the image stamped f was taken at pose time f + tau.
The pose belongs to a whole scan, so this is not the offset from the scan's points in front of the camera: compare two cameras with each other (front minus stereo). Bootstrap over blocks of 2 s; SHIFT = known error [s].
usage (ROS container): image_lag_yaw.py <coda_windows dir> <front|stereo> <window> ..."""
import sys, os, cv2, numpy as np
from multiprocessing import Pool
sys.path[:0]=[str(__import__('pathlib').Path(__file__).resolve().parents[1])]
from depth_lag_yaw import reader, rot, st
SH = float(os.environ.get('SHIFT', 0)); TAU = np.arange(-.4, .4001, .01)
def gray(m):
    z=np.frombuffer(m.data,np.uint16 if m.encoding=='16UC1' else np.float32).reshape(m.height,m.width).astype(np.float32)*(1e-3 if m.encoding=='16UC1' else 1); z=np.where(np.isfinite(z)&(z>.3),z,25.); z=np.clip(z,.5,25)
    return cv2.medianBlur((255*(1-np.log(z/.5)/np.log(50))).astype(np.uint8),5)
def one(a):
    D, cam, w = a; b = f'{D}/coda{w}'; S = b if cam == 'front' else b + ('_stereo_tc' if w.startswith('10_') else '_stereo'); n = f'/{cam}_camera/camera/depth/'
    od = [(st(m), m.pose.pose.orientation) for _, m in reader(b + '_odom', ['/odometry/filtered'])]; t = np.array([x[0] for x in od]); R = [rot(q.x, q.y, q.z, q.w) for _, q in od]; yaw = np.unwrap([np.arctan2(m[1, 0], m[0, 0]) for m in R])
    K = None; pv = None; o = []; sc = .5
    for tp, m in reader(S, [n + 'camera_info', n + 'image_rect_raw']):
        if tp.endswith('info'): K = np.array(m.k).reshape(3, 3); dist = np.array(m.d); continue
        if K is None: continue
        g = cv2.resize(gray(m), None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA); f = st(m) + SH
        if pv is not None and .02 < f - pv[0] < .25:
            p = cv2.goodFeaturesToTrack(pv[1], 300, .01, 12)
            if p is not None and len(p) > 40:
                q, ok, _ = cv2.calcOpticalFlowPyrLK(pv[1], g, p, None, winSize=(21, 21), maxLevel=4); bk, ok2, _ = cv2.calcOpticalFlowPyrLK(g, pv[1], q, None, winSize=(21, 21), maxLevel=4)
                k = (ok[:, 0] == 1) & (ok2[:, 0] == 1) & (np.linalg.norm((bk - p)[:, 0], axis=1) < .7)
                if k.sum() > 30:
                    u = [cv2.undistortPoints(x[k].astype(np.float64) / sc, K, dist if len(dist) in (4, 5, 8) else None)[:, 0, 0] for x in (p, q)]
                    o.append((pv[0], f, np.median(np.arctan(u[1]) - np.arctan(u[0])), w))      # the robot turns left: the scene moves right
        pv = (f, g)
    if not o: return []
    F0, F1, d = (np.array([x[i] for x in o], float) for i in range(3)); ok = (F0 > t[0] + .4) & (F1 < t[-1] - .4)
    Y = np.stack([np.interp(F1 + c, t, yaw) - np.interp(F0 + c, t, yaw) for c in TAU], 1)
    return [(w, F0[i], d[i], Y[i]) for i in np.flatnonzero(ok)]
def best(d, Y):
    e = np.abs(d[:, None] - Y); c = np.minimum(e, .03).mean(0); i = int(c.argmin())
    return TAU[i], c
if __name__ == '__main__':
    D, cam, W = sys.argv[1:3] + [sys.argv[3:]]
    with Pool(int(os.environ.get('NP', 4))) as P: res = P.map(one, [(D, cam, w) for w in W], chunksize=1)
    G = [(w, r) for w, r in zip(W, res)] + [('seq ' + q, [x for w, r in zip(W, res) if w.split('_')[0] == q for x in r]) for q in sorted({w.split('_')[0] for w in W})]
    for w, r in G:
        if len(r) < 40: print(cam, w, len(r), 'image pairs: too few'); continue
        d = np.array([x[2] for x in r]); Y = np.stack([x[3] for x in r]); bl = np.array([hash((x[0], int(x[1] / 2))) for x in r]); u = np.unique(bl); g = np.random.default_rng(0); tau, c = best(d, Y)
        bs = [best(d[i], Y[i])[0] for i in (np.concatenate([np.flatnonzero(bl == q) for q in g.choice(u, len(u))]) for _ in range(200))]
        print('%-6s %-6s image pairs %4d | tau %+4.0f ms  95%% [%+.0f, %+.0f] | mean error deg %.2f at tau, %.2f at 0, %.2f on average | correlation %.2f' % (cam, w, len(r), 1e3 * tau, *(1e3 * np.percentile(bs, [2.5, 97.5])), np.degrees(c.min()), np.degrees(c[40]), np.degrees(c.mean()), np.corrcoef(d, Y[:, int(c.argmin())])[0, 1]))
