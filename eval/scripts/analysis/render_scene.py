#!/usr/bin/env python3
"""SINS boxes and annotations on the stereo image and on the LiDAR scan from above (23/12). usage: render_scene.py <out dir> <window> <x> <y> <half size m> <t,t,...>
Green = annotation (label: class id), red = SINS dynamic, blue = SINS potentially dynamic, grey = LiDAR points 0.3-2.5 m above the odometry origin. PS2 rep 1.
The output shows CODa images: keep it local, never commit it."""
import sys; sys.path[:0] = ['eval']
from pathlib import Path
import numpy as np, pandas as pd, cv2
from rosbags.highlevel import AnyReader
from harness.ros_io import typestore, stamp_ns, load_obstacles
D = Path.home() / 'datasets_SINS/derived'; out, w, X, Y, H, TT = sys.argv[1], sys.argv[2], *map(float, sys.argv[3:6]), [float(q) for q in sys.argv[6].split(',')]
c = w if '_' in w else '0_' + w; sb = D / f'coda_windows/coda{c}_stereo{"_tc" if c.startswith("10_") else ""}'; run = D / f'sins_final/dev/pairsplit2_aw/coda/PS2/{w}_r1/PS2_v2_coda{c}'
def M(t, q):
    x, y, z, s = q.x, q.y, q.z, q.w; T = np.eye(4); T[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*s), 2*(x*z+y*s)], [2*(x*y+z*s), 1-2*(x*x+z*z), 2*(y*z-x*s)], [2*(x*z-y*s), 2*(y*z+x*s), 1-2*(x*x+y*y)]]; T[:3, 3] = [t.x, t.y, t.z]; return T
def msgs(b, topic):
    with AnyReader([Path(b)], default_typestore=typestore()) as r:
        for k, _, raw in r.messages([k for k in r.connections if k.topic == topic]): yield r.deserialize(raw, k.msgtype)
G = {}
for b in (sb, D / f'coda_windows/coda{c}', run):
    for m in msgs(b, '/tf_static'):
        for t in m.transforms: T = M(t.transform.translation, t.transform.rotation); G.setdefault(t.header.frame_id, {})[t.child_frame_id] = T; G.setdefault(t.child_frame_id, {})[t.header.frame_id] = np.linalg.inv(T)
def chain(a, b):
    q = [(a, np.eye(4))]; seen = {a}
    for n, T in q:
        if n == b: return T
        for m, U in G.get(n, {}).items():
            if m not in seen: seen.add(m); q.append((m, T @ U))
od = [(stamp_ns(m.header) / 1e9, m.child_frame_id, M(m.pose.pose.position, m.pose.pose.orientation)) for m in msgs(D / f'coda_windows/coda{c}_odom', '/odometry/filtered')]; ot = np.array([o[0] for o in od]); base = od[0][1]
K = np.array(next(msgs(sb, '/stereo_camera/camera/color/camera_info')).k).reshape(3, 3); cam = [f for f in G if f.startswith('stereo') and 'color' in f and 'optical' in f][0]; Bc = chain(base, cam)
g = pd.read_csv(D / f'coda_windows/coda{c}_gt.csv', keep_default_na=False); t0 = g.t_ns.min() / 1e9; g = g[g['class'] != ''].astype({q: float for q in 'x y z l w h yaw'.split()}); ob = load_obstacles(run)[0]; ob = ob[ob.l.notna()]
want = [t0 + t for t in TT]
def near(it, tol=.06):
    d = {}
    for m in it:
        t = stamp_ns(m.header) / 1e9
        for q in want:
            if abs(t - q) < tol and (q not in d or abs(t - q) < d[q][0]): d[q] = (abs(t - q), t, m)
    return d
I, L = near(msgs(sb, '/stereo_camera/camera/color/image_raw')), near(msgs(D / f'coda_windows/coda{c}', '/velodyne_points'))
def corners(r):
    k, s = np.cos(r.yaw), np.sin(r.yaw); q = np.array([[a * r.l / 2, b * r.w / 2] for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1))]); return q @ np.array([[k, s], [-s, k]]) + [r.x, r.y]
for q, tt in zip(want, TT):
    if q not in L: print('no scan', tt); continue
    P = od[int(np.argmin(abs(ot - q)))][2]; A = np.full((900, 900, 3), 255, np.uint8); px = lambda p: (np.stack([(p[:, 0] - X + H) / (2 * H) * 900, 900 - (p[:, 1] - Y + H) / (2 * H) * 900], 1)).round().astype(int)
    m = L[q][2]; off = {f.name: f.offset for f in m.fields}; a = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step); xyz = np.stack([a[:, off[n]:off[n] + 4].copy().view(np.float32)[:, 0] for n in 'xyz'], 1); xyz = xyz[np.isfinite(xyz).all(1)]
    p = (P @ chain(base, m.header.frame_id) @ np.c_[xyz, np.ones(len(xyz))].T).T[:, :3]; zr = P[2, 3]; k = (abs(p[:, 0] - X) < H) & (abs(p[:, 1] - Y) < H); gz = np.percentile(p[k][:, 2], 5) if k.any() else zr
    k &= (p[:, 2] > gz + .25) & (p[:, 2] < gz + 2.5); [cv2.circle(A, tuple(map(int, u)), 1, (130, 130, 130), -1) for u in px(p[k])]
    im = np.asarray(I[q][2].data, np.uint8).reshape(I[q][2].height, I[q][2].width, 3)[..., ::-1].copy() if q in I else np.zeros((1024, 1224, 3), np.uint8); inv = np.linalg.inv(P @ Bc)
    gg = g[g.t_ns == g.t_ns.iloc[(g.t_ns / 1e9 - q).abs().argmin()]]; ts = ob.t_ns.unique(); oo = ob[ob.t_ns == ts[np.argmin(abs(ts / 1e9 - q))]]
    for R, gtq in ((gg, 1), (oo, 0)):
        for r in R.itertuples():
            cs = corners(r); col = (0, 170, 0) if gtq else (0, 0, 230) if r.state == 'dynamic' else (230, 90, 0); name = f'{r[R.columns.get_loc("class") + 1]} {r.track_id}' if gtq else f'{"D" if r.state == "dynamic" else "PD"}{r.track_id}'
            if abs(r.x - X) < H + 3 and abs(r.y - Y) < H + 3: u = px(cs); cv2.polylines(A, [u.reshape(-1, 1, 2)], True, col, 2 if gtq else 3); cv2.putText(A, name, (int(u[:, 0].max()) + 2, int(u[:, 1].min() if gtq else u[:, 1].max())), 0, .5, col, 1)
            z = np.array([r.z - r.h / 2, r.z + r.h / 2]); v = (inv @ np.array([[*e, zz, 1] for zz in z for e in cs]).T).T[:, :3]
            if (v[:, 2] < .5).any() or np.linalg.norm([r.x - P[0, 3], r.y - P[1, 3]]) > 20: continue
            uv = (K @ v.T).T; uv = uv[:, :2] / uv[:, 2:]
            if uv[:, 0].max() < 0 or uv[:, 0].min() > im.shape[1] or uv[:, 1].max() < 0: continue
            (x0, y0), (x1, y1) = uv.min(0), uv.max(0); cv2.rectangle(im, (int(x0), int(y0)), (int(x1), int(y1)), col, 2 if gtq else 4); cv2.putText(im, name, (int(x0), int(y0) - 5 if gtq else int(y1) + 20), 0, .7, col, 2)
    cv2.putText(A, f'{w} t={tt:.1f}s', (10, 30), 0, .9, (0, 0, 0), 2); r_ = px(P[:2, 3][None])[0]; cv2.circle(A, tuple(map(int, r_)), 8, (0, 0, 0), -1)
    im = cv2.resize(im, (int(im.shape[1] * 900 / im.shape[0]), 900)); cv2.imwrite(f'{out}/{w}_{tt:05.1f}.jpg', np.hstack([im, A]), [1, 88]); print('ok', w, tt)
