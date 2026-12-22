#!/usr/bin/env python3
"""fig:res-failures panels (22/12), one npz per case for SINS_paper figures/src/data/failure_{1,2,3}.npz:
 image (crop ~400x300 of the camera SINS uses, faces pixelated; absent when the object is outside every FOV), bev (Nx2, 12x12 m
 window centred on the object, odom axes), gt_boxes / sins_boxes (cx, cy, l, w, yaw in the window frame) with gt_cls / sins_state
 (D/PD/S) / sins_cls, gt_target / sins_target (index of the object, -1 none), yolo (2D boxes in the crop) with yolo_cls, meta.
usage: failure_export.py <case> <window> <t_ns> <gt id | track_N> <out.npz> [--png x.png] [--faces x0,y0,x1,y1 (full image) ...]"""
import argparse, json, sys
from pathlib import Path
import numpy as np, pandas as pd
sys.path.insert(0, str(Path(__file__).resolve().parent)); import failure_frames as F   # noqa: E402
from PIL import Image; from rosbags.highlevel import AnyReader; from scipy.spatial.transform import Rotation as R
ap = argparse.ArgumentParser(); [ap.add_argument(x) for x in ('case', 'w', 't', 'target', 'out')]; ap.add_argument('--png'); ap.add_argument('--cam', help='use this camera only (front_camera | stereo_camera)'); ap.add_argument('--faces', nargs='*', default=[]); A = ap.parse_args(); t0 = int(A.t)
W = f'coda{A.w if "_" in A.w else "0_" + A.w}'; CW = F.D / 'coda_windows'; H = 6.0; SN = dict(static='S', dynamic='D', potentially_dynamic='PD', tracked='U'); st = lambda m: m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
T44 = lambda p, q: np.vstack([np.c_[R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(), [p.x, p.y, p.z]], [0, 0, 0, 1]])
g = pd.read_csv(CW / f'{W}_gt.csv', keep_default_na=False); g = g[g.track_id >= 0]; t = g.t_ns.unique()[np.argmin(abs(g.t_ns.unique() - t0))]; g = g[g.t_ns == t].reset_index(drop=True)
T, Y = F.tracks(F.run_of(A.w)); tt = np.array(sorted(T)); k = tt[np.argmin(abs(tt - t0))]; L = T[k]
c0 = next((a[1], a[2]) for a in L if a[0] == A.target) if A.target.startswith('track') else tuple(g[g.track_id == int(A.target)][['x', 'y']].iloc[0])
with AnyReader([CW / f'{W}_odom']) as r:
    O = [(st(m), T44(m.pose.pose.position, m.pose.pose.orientation)) for m in (r.deserialize(raw, c.msgtype) for c, _, raw in r.messages([c for c in r.connections if c.topic == '/odometry/filtered']))]
pose = lambda x: O[int(np.argmin([abs(o[0] - x) for o in O]))][1]


def bag(p):
    tf, K, wh, img, cl = {}, {}, {}, {}, None
    with AnyReader([p]) as r:
        for c, _, raw in r.messages([c for c in r.connections if c.topic == '/tf_static' or c.topic.endswith('color/camera_info')]):
            m = r.deserialize(raw, c.msgtype)
            if c.topic == '/tf_static':
                for q in m.transforms: tf[q.child_frame_id] = (q.header.frame_id, T44(q.transform.translation, q.transform.rotation))
            elif c.topic not in K: K[c.topic] = (np.array(m.k).reshape(3, 3), m.header.frame_id)
        for c, _, raw in r.messages([c for c in r.connections if c.topic == '/velodyne_points' or c.topic.endswith('color/image_raw')], start=t0 - 4 * 10**8, stop=t0 + 6 * 10**8):
            m = r.deserialize(raw, c.msgtype); s = st(m)
            if c.topic == '/velodyne_points':
                if cl is None or abs(s - k) < abs(cl[0] - k): cl = (s, m)
            elif c.topic not in img or abs(s - k) < abs(img[c.topic][0] - k): img[c.topic] = (s, m)
    return tf, K, img, cl


def chain(tf, f):
    M = np.eye(4)
    while f != 'base_link': f, q = tf[f]; M = q @ M
    return M


tf, K, img, cl = bag(CW / W); s, m = cl; o = {f.name: f.offset for f in m.fields}; a = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)
P = np.stack([a[:, o[x]:o[x] + 4].copy().view(np.float32)[:, 0] for x in 'xyz'], 1); P = P[np.isfinite(P).all(1)]; P = (pose(s) @ chain(tf, 'velodyne') @ np.c_[P, np.ones(len(P))].T).T[:, :3]
near = (abs(P[:, 0] - c0[0]) < H) & (abs(P[:, 1] - c0[1]) < H); zg = np.percentile(P[near, 2], 2); bev = P[near & (P[:, 2] > zg + 0.15) & (P[:, 2] < zg + 2.5), :2] - c0
gb = g[(abs(g.x - c0[0]) < H) & (abs(g.y - c0[1]) < H)]; sb = [x for x in L if abs(x[1] - c0[0]) < H and abs(x[2] - c0[1]) < H]
d = dict(bev=bev.astype(np.float32), gt_boxes=np.array([[q.x - c0[0], q.y - c0[1], q.l, q.w, q.yaw] for q in gb.itertuples()]).reshape(-1, 5), gt_cls=np.array(gb['class'].tolist()),
         sins_boxes=np.array([[x[1] - c0[0], x[2] - c0[1], x[3], x[4], x[5]] for x in sb]).reshape(-1, 5), sins_state=np.array([SN.get(x[6], x[6]) for x in sb]), sins_cls=np.array([x[7] for x in sb]),
         gt_target=-1 if A.target.startswith('track') else gb.track_id.astype(int).tolist().index(int(A.target)), sins_target=[x[0] for x in sb].index(A.target) if A.target.startswith('track') else -1)
meta = dict(case=A.case, window=W, t_ns_gt=int(t), t_ns_sins=int(k), run=str(F.run_of(A.w).relative_to(F.D.parent)), target=A.target, center_odom=[float(v) for v in c0])
rep = [f"target {A.target}; SINS in window: " + ', '.join(f"{x[0]} {SN.get(x[6])} {x[7]} d={np.hypot(x[1] - c0[0], x[2] - c0[1]):.1f}" for x in sb)]
z0 = zg if A.target.startswith('track') else None
for b in (CW / W, CW / f'{W}_stereo'):
    if not b.exists(): continue
    tf2, K2, im2, _ = (tf, K, img, cl) if b.name == W else bag(b)
    for top, (s2, m2) in im2.items():
        info = top.replace('image_raw', 'camera_info'); Km, fr = K2[info]; both = {**tf, **tf2}; Tco = np.linalg.inv(pose(s2) @ chain(both, fr)); cam = top.split('/')[1]
        uvb = lambda q: None if (V := (Tco @ np.c_[np.array([[q.x + np.cos(q.yaw) * e * q.l - np.sin(q.yaw) * f * q.w, q.y + np.sin(q.yaw) * e * q.l + np.cos(q.yaw) * f * q.w, q.z + h * q.h] for e in (-.5, .5) for f in (-.5, .5) for h in (-.5, .5)]), np.ones(8)].T)[:3])[2].min() < 0.5 else [*(Km @ V / V[2])[:2].min(1), *(Km @ V / V[2])[:2].max(1)]
        X = (Tco @ [*c0, (g[g.track_id == int(A.target)].z.iloc[0] if z0 is None else z0 + 0.7), 1])[:3]; u = (Km @ X)[:2] / X[2] if X[2] > 0.5 else np.array([-1e4, -1e4])
        rep.append(f'{cam}: target pixel {u.round()} image {m2.width}x{m2.height} dt {(s2 - k) / 1e6:.0f} ms')
        if not (0 <= u[0] < m2.width and 0 <= u[1] < m2.height) or 'image' in d or (A.cam and cam != A.cam): continue
        I = np.frombuffer(bytes(m2.data), np.uint8).reshape(m2.height, m2.step)[:, :m2.width * 3].reshape(m2.height, m2.width, 3).copy(); I = I[..., ::-1].copy() if 'bgr' in m2.encoding else I
        yt = Y.get(cam, {}); ky = min(yt, key=lambda q: abs(q - s2)) if yt else None; yb = [(x - w / 2, y - h / 2, x + w / 2, y + h / 2, c) for x, y, w, h, c in (yt[ky] if yt else [])]
        head = [(x0, y0 - .05 * (y1 - y0), x1, y0 + .35 * (y1 - y0)) for x0, y0, x1, y1, c in yb if c == 'person'] + [(v[0] - 4, v[1] - .12 * (v[3] - v[1]), v[2] + 4, v[1] + .35 * (v[3] - v[1])) for q, c in zip(g.itertuples(), g['class']) if c == 'Pedestrian' and (v := uvb(q))] + [[float(v) for v in f.split(',')] for f in A.faces]
        for x0, y0, x1, y1 in head:
            x0, y0, x1, y1 = max(0, int(x0)), max(0, int(y0)), min(m2.width, int(x1)), min(m2.height, int(y1))
            if x1 - x0 > 1 and y1 - y0 > 1: I[y0:y1, x0:x1] = np.asarray(Image.fromarray(I[y0:y1, x0:x1]).resize((max(1, (x1 - x0) // 10), max(1, (y1 - y0) // 10)), Image.BILINEAR).resize((x1 - x0, y1 - y0), Image.NEAREST))
        cx = int(np.clip(u[0], 200, max(200, m2.width - 200))); cy = int(np.clip(u[1], 150, max(150, m2.height - 150))); off = np.array([cx - 200, cy - 150] * 2, float); d['image'] = I[cy - 150:cy + 150, cx - 200:cx + 200].copy()
        d['yolo'] = np.array([np.array(q[:4]) - off for q in yb]).reshape(-1, 4); d['yolo_cls'] = np.array([q[4] for q in yb]); d['target_px'] = u - off[:2]
        G = [(np.array(v) - off, c) for q, c in zip(g.itertuples(), g['class']) if (v := uvb(q))]; d['gt_px'] = np.array([q[0] for q in G]).reshape(-1, 4); d['gt_px_cls'] = np.array([q[1] for q in G]); meta.update(camera=cam, t_ns_image=int(s2))
np.savez_compressed(A.out, **d, meta=json.dumps(meta)); print('\n'.join(rep)); print(json.dumps(meta), 'image' in d, 'bev', len(bev), 'gt', len(gb))
if A.png:
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt; from matplotlib.patches import Polygon
    f, ax = plt.subplots(1, 2, figsize=(13, 5.5)); ax[1].scatter(*bev.T, s=1, c='.5'); q4 = lambda b: np.array([[b[0] + np.cos(b[4]) * e * b[2] - np.sin(b[4]) * h * b[3], b[1] + np.sin(b[4]) * e * b[2] + np.cos(b[4]) * h * b[3]] for e, h in ((.5, .5), (-.5, .5), (-.5, -.5), (.5, -.5))])
    for b in d['gt_boxes']: ax[1].add_patch(Polygon(q4(b), fill=False, ec='g', lw=1.5))
    for b, s_, c in zip(d['sins_boxes'], d['sins_state'], d['sins_cls']): ax[1].add_patch(Polygon(q4(b), fill=False, ec=dict(D='r', PD='orange').get(s_, 'b'), lw=1)); ax[1].text(b[0], b[1], f'{s_} {c}', fontsize=6)
    ax[1].plot(0, 0, 'k+'); ax[1].set_aspect('equal'); ax[1].set_xlim(-6, 6); ax[1].set_ylim(-6, 6)
    if 'image' in d: ax[0].imshow(d['image']); ax[0].plot(*d['target_px'], 'r+'); [ax[0].add_patch(plt.Rectangle(b[:2], *(b[2:] - b[:2]), fill=False, ec='y')) for b in d['yolo']]; [ax[0].add_patch(plt.Rectangle(b[:2], *(b[2:] - b[:2]), fill=False, ec='g', lw=.6)) for b in d['gt_px']]; ax[0].set_xlim(0, 400); ax[0].set_ylim(300, 0)
    plt.savefig(A.png, dpi=65)
