"""Real time offset of a depth camera from the LiDAR, from the STILL scene: tau such that a frame stamped f shows the LiDAR's scene labelled f + tau.
Per frame: the scan nearest in time is projected into the depth image; the yaw correction of the camera pose that makes most points agree (|dz| < 6%) is d.
When the robot turns at w [rad/s], a wrong stamp needs d = tau * w; a wrong extrinsic or depth scale gives a constant, not a slope. tau = slope of d on w (robust, bootstrap over blocks of 2 s).
usage (ROS container): depth_lag_yaw.py <coda_windows dir> <cam: front|stereo> <window> ...   (stereo: depth from the pair, as stereo_depth_node.py)"""
import sys, os, cv2, numpy as np, rosbag2_py as r
from multiprocessing import Pool
from rclpy.serialization import deserialize_message as des
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2 as pc
def reader(p, topics):
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=p, storage_id=''), r.ConverterOptions('', '')); T = {t.name: t.type for t in R.get_all_topics_and_types()}
    R.set_filter(r.StorageFilter(topics=[t for t in topics if t in T]))
    while R.has_next():
        t, x, _ = R.read_next(); m = des(x, get_message(T[t])); yield t, m
def rot(x, y, z, w): return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def mat(q, p): M = np.eye(4); M[:3, :3] = rot(q.x, q.y, q.z, q.w); M[:3, 3] = p.x, p.y, p.z; return M
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
SHIFT = float(os.environ.get('SHIFT', 0))   # [s] known error added to the stamps, to check the tool: tau must move by -SHIFT
STEP = int(os.environ.get('STEP', 1))     # stereo: every n-th pair
YAW = np.radians(np.arange(-6, 6.01, .2))
def one(a):
    D, cam, w = a; b = f'{D}/coda{w}'; S = b if cam == 'front' else b + ('_stereo_tc' if w.startswith('10_') else '_stereo'); n = f'{cam}_camera'
    tf = {}
    for p in {b, S}:
        for _, m in reader(p, ['/tf_static']):
            for t in m.transforms: tf[t.child_frame_id] = (t.header.frame_id, mat(t.transform.rotation, t.transform.translation))
    def chain(f):
        M = np.eye(4)
        while f in tf and f != 'base_link': M = tf[f][1] @ M; f = tf[f][0]
        assert f == 'base_link', (f, tf.keys()); return M
    od = [(st(m), m.pose.pose) for _, m in reader(b + '_odom', ['/odometry/filtered'])]
    t = np.array([x[0] for x in od]); P = np.array([[x[1].position.x, x[1].position.y, x[1].position.z] for x in od]); Q = np.array([[x[1].orientation.x, x[1].orientation.y, x[1].orientation.z, x[1].orientation.w] for x in od])
    for i in range(1, len(Q)):
        if Q[i] @ Q[i-1] < 0: Q[i] *= -1
    def pose(s):
        q = np.array([np.interp(s, t, Q[:, k]) for k in range(4)]); q /= np.linalg.norm(q); M = np.eye(4); M[:3, :3] = rot(*q); M[:3, 3] = [np.interp(s, t, P[:, k]) for k in range(3)]; return M
    yaw = np.unwrap([np.arctan2(rot(*q)[1, 0], rot(*q)[0, 0]) for q in Q])
    scans = []; lf = None
    for _, m in reader(b, ['/velodyne_points']):
        x = pc.read_points_numpy(m, field_names=('x', 'y', 'z')); x = x[np.isfinite(x).all(1)]; lf = m.header.frame_id; scans.append((st(m), x))
    TL = chain(lf); lt = np.array([s[0] for s in scans])
    def frames():
        if cam == 'front':
            K = None; f0 = None
            for tp, m in reader(S, [f'/{n}/camera/depth/camera_info', f'/{n}/camera/depth/image_rect_raw']):
                if tp.endswith('info'): K = np.array(m.k).reshape(3, 3); f0 = m.header.frame_id
                elif K is not None: yield st(m), np.frombuffer(m.data, np.uint16).reshape(m.height, m.width) / 1000., K, m.header.frame_id
        else:
            sg = cv2.StereoSGBM_create(minDisparity=0, numDisparities=96, blockSize=5, P1=200, P2=800, uniquenessRatio=10, speckleWindowSize=100, speckleRange=2, disp12MaxDiff=1, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
            K = B = None; L = {}; Rr = {}; cnt = 0
            for tp, m in reader(S, [f'/{n}/camera/color/image_raw', f'/{n}/right/image_raw', f'/{n}/camera/color/camera_info', f'/{n}/right/camera_info']):
                if tp.endswith('color/camera_info'): K = np.array(m.k).reshape(3, 3); continue
                if tp.endswith('right/camera_info'): B = -m.p[3] / m.p[0]; continue
                (L if 'color' in tp else Rr)[st(m)] = m
                for k in list(set(L) & set(Rr)):
                    if K is None or not B: continue
                    l, q = L.pop(k), Rr.pop(k); cnt += 1
                    if cnt % STEP: continue
                    g = cv2.cvtColor(np.frombuffer(l.data, np.uint8).reshape(l.height, l.width, -1), cv2.COLOR_RGB2GRAY); q = np.frombuffer(q.data, np.uint8).reshape(q.height, q.width)
                    d = sg.compute(cv2.resize(g, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA), cv2.resize(q, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)).astype(np.float32) / 16
                    z = np.where(d > .5, K[0, 0] * .5 * B / np.maximum(d, .5), 0); K2 = K.copy(); K2[:2] *= .5; yield k, z, K2, l.header.frame_id
    out = []
    for f, Z, K, fr in frames():
        f += SHIFT
        j = np.argmin(abs(lt - f))
        if abs(lt[j] - f) > .08 or f < t[0] + .1 or f > t[-1] - .1: continue
        X = scans[j][1]; X = X[(np.linalg.norm(X, axis=1) > .8) & (np.linalg.norm(X, axis=1) < 14)]
        W = pose(f); TC = np.linalg.inv(chain(fr)); X = (np.linalg.inv(W) @ pose(lt[j]) @ TL @ np.c_[X, np.ones(len(X))].T)      # in base_link at f
        X = X[:, X[2] > .25]; sc = []
        for dy in YAW:                                       # camera turned by dy: the scene turns by -dy in its frame
            c, s = np.cos(-dy), np.sin(-dy); Y = X.copy(); Y[0], Y[1] = c * X[0] - s * X[1], s * X[0] + c * X[1]; Y = TC @ Y; k = Y[2] > .8; Y = Y[:3, k]
            u = np.rint(K[0, 0] * Y[0] / Y[2] + K[0, 2]).astype(int); v = np.rint(K[1, 1] * Y[1] / Y[2] + K[1, 2]).astype(int); k = (u >= 0) & (v >= 0) & (u < Z.shape[1]) & (v < Z.shape[0]); z = Z[v[k], u[k]]; g = (z > .8) & (z < 12)
            sc.append((abs(z[g] - Y[2, k][g]) < .06 * Y[2, k][g]).mean() if g.sum() > 300 else np.nan)
        sc = np.array(sc)
        if np.isnan(sc).any(): continue
        i = int(sc.argmax())
        if i in (0, len(sc) - 1) or sc[i] - np.median(sc) < .05: continue
        q = sc[i-1:i+2]; e = .5 * (q[0] - q[2]) / (q[0] - 2 * q[1] + q[2] - 1e-9)
        out.append((f, YAW[i] + np.clip(e, -1, 1) * (YAW[1] - YAW[0]), (np.interp(f + .1, t, yaw) - np.interp(f - .1, t, yaw)) / .2, sc[i], w))
    return out
def fit(o):
    w, d = o[:, 2], o[:, 1]; k = np.ones(len(o), bool)
    for _ in range(5): s = np.polyfit(w[k], d[k], 1); e = abs(d - np.polyval(s, w)); k = e < 3 * 1.48 * np.median(e[k]) + 1e-6
    return s
if __name__ == '__main__':
    D, cam, W = sys.argv[1], sys.argv[2], sys.argv[3:]
    with Pool(int(os.environ.get('NP', 8))) as P: res = P.map(one, [(D, cam, w) for w in W], chunksize=1)
    def show(name, rows):
        if len(rows) < 40: print(name, len(rows), 'frames: too few'); return
        o = np.array([x[:4] for x in rows]); s = fit(o); bl = np.array([hash((x[4], int(x[0] / 2))) for x in rows]); u = np.unique(bl); g = np.random.default_rng(0)
        bs = [fit(o[np.concatenate([np.flatnonzero(bl == q) for q in g.choice(u, len(u))])])[0] for _ in range(300)]
        print('%-14s frames %4d | turning > 5 deg/s %3.0f%% | tau %+5.0f ms  95%% [%+.0f, %+.0f] | constant yaw %+.2f deg | agreement at the best %.2f' % (name, len(o), 100 * np.mean(abs(o[:, 2]) > .087), 1e3 * s[0], *(1e3 * np.percentile(bs, [2.5, 97.5])), np.degrees(s[1]), np.median(o[:, 3])))
    for w, x in zip(W, res): show(f'{cam} {w}', x)
    for q in sorted({w.split('_')[0] for w in W}): show(f'{cam} seq {q}', [y for w, x in zip(W, res) if w.split('_')[0] == q for y in x])
