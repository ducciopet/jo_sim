#!/usr/bin/env python3
"""fig:platform-data panel (e) ForeLab: one frame of the front colour camera with the motion-capture people projected as
boxes (cache format of SINS_paper figures/src/platform_data.py). Faces are pixelated HERE, in the image stored in the
cache (user rule: faces blurred on the LOQ before any image goes into SINS_paper): the head region of every projected
box plus any extra region given with --faces x0,y0,x1,y1 (people without a helmet, found by looking at the frame).
No GPS/EXIF (the cache holds pixels only). usage: export_platform_forelab.py <seq> <t_ns> <out.npz> [--faces ...]"""
import argparse, io, sys
from pathlib import Path
import numpy as np, pandas as pd
from PIL import Image
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation as R
FL = Path(__file__).resolve().parents[3] / 'bags/forelab_loq'
CAM = 'front_camera_color_optical_frame'
BASE_H = 0.373   # forelab_prepare.py: GT z is from the floor, odom has base_link at z = 0


def pixelate(img, box, block=12):   # = platform_data.pixelate
    x0, y0, x1, y1 = [int(round(v)) for v in box]
    h, w = img.shape[:2]
    x0, y0, x1, y1 = max(0, x0), max(0, y0), min(w, x1), min(h, y1)
    if x1 - x0 < 2 or y1 - y0 < 2:
        return
    reg = Image.fromarray(img[y0:y1, x0:x1])
    sw, sh = max(1, (x1 - x0) // block), max(1, (y1 - y0) // block)
    img[y0:y1, x0:x1] = np.asarray(reg.resize((sw, sh), Image.BILINEAR).resize((x1 - x0, y1 - y0), Image.NEAREST))


def T(p, q):
    M = np.eye(4); M[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); M[:3, 3] = [p.x, p.y, p.z]; return M


a = argparse.ArgumentParser(); a.add_argument('seq'); a.add_argument('t_ns', type=int); a.add_argument('out')
a.add_argument('--faces', nargs='*', default=[]); a.add_argument('--png')
A = a.parse_args()
tfs, K, img, odo = {}, None, None, []
with AnyReader([FL / f'forelab_{A.seq}']) as r:
    for c, t, raw in r.messages([c for c in r.connections if c.topic in ('/tf_static', '/front_camera/camera/color/camera_info')]):
        m = r.deserialize(raw, c.msgtype)
        if c.topic == '/tf_static':
            for tr in m.transforms: tfs[tr.child_frame_id] = (tr.header.frame_id, T(tr.transform.translation, tr.transform.rotation))
        elif K is None: K = np.array(m.k).reshape(3, 3)
        if K is not None and CAM in tfs: break
    best = None
    for c, t, raw in r.messages([c for c in r.connections if c.topic == '/front_camera/camera/color/image_raw/compressed'],
                                start=A.t_ns - 2 * 10**8 - 2 * 10**9, stop=A.t_ns + 2 * 10**8 + 2 * 10**9):
        m = r.deserialize(raw, c.msgtype); ts = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        if best is None or abs(ts - A.t_ns) < abs(best[0] - A.t_ns): best = (ts, bytes(m.data))
with AnyReader([FL / f'odom_forelab_{A.seq}']) as r:
    for c, t, raw in r.messages():
        m = r.deserialize(raw, c.msgtype)
        if c.topic == '/odometry/filtered': odo.append((m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, T(m.pose.pose.position, m.pose.pose.orientation)))
Tb, f = np.eye(4), CAM
while f != 'base_link': p, Tp = tfs[f]; Tb, f = Tp @ Tb, p
ts_img, jpg = best
img = np.array(Image.open(io.BytesIO(jpg)).convert('RGB'))
j = int(np.argmin([abs(o[0] - ts_img) for o in odo])); Tco = np.linalg.inv(odo[j][1] @ Tb)
g = pd.read_csv(FL / f'prepared_lever/forelab_{A.seq}_gt.csv'); g = g[(g.track_id >= 0)]
tg = g.t_ns.unique()[np.argmin(np.abs(g.t_ns.unique() - ts_img))]; g = g[g.t_ns == tg]
boxes = []
for q in g.itertuples():
    # image-plane box of the person: centre column from the floor to the top of the GT box, +- w/2 across the view ray
    # (the projected corners of the 3D box overshoot for people close to the camera)
    cs = np.array([[q.x, q.y, q.z - BASE_H + dz, 1] for dz in (-q.h / 2, q.h / 2)])
    pc = (Tco @ cs.T)[:3]
    if (pc[2] < 0.3).any(): continue
    uv = (K @ pc)[:2] / pc[2]
    half = q.w / 2 * K[0, 0] / pc[2].mean()
    uv = np.concatenate([uv - [[half], [0]], uv + [[half], [0]]], axis=1)
    b = [uv[0].min(), uv[1].min(), uv[0].max(), uv[1].max()]
    if b[2] < 0 or b[0] > img.shape[1] or b[3] < 0 or b[1] > img.shape[0]: continue
    boxes.append(b)
boxes = np.array(boxes).reshape(-1, 4)
for b in boxes:                        # head region, as platform_data.py does at draw time
    h = b[3] - b[1]; pixelate(img, (b[0], b[1] - 0.1 * h, b[2], b[1] + 0.4 * h))
faces = np.array([[float(v) for v in s.split(',')] for s in A.faces]).reshape(-1, 4)
for b in faces: pixelate(img, b)
np.savez_compressed(A.out, image=img, boxes=boxes, cls=np.array(['person'] * len(boxes)), faces=faces, title='(e) ForeLab')
if A.png: Image.fromarray(img).save(A.png)
print('image', ts_img, 'gt', tg, 'dt_ms', (ts_img - tg) / 1e6, 'boxes', np.round(boxes).astype(int).tolist(), 'odom dt ms', (odo[j][0] - ts_img) / 1e6)
