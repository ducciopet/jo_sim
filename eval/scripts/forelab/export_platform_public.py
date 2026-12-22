#!/usr/bin/env python3
"""fig:platform-data panels (b) CODa, (c) DOALS, (d) JRDB (cache format of SINS_paper figures/src/platform_data.py; 22/12).
Faces are pixelated HERE before anything is saved: head region of every annotated person, the head labels of JRDB, and any
extra region given with --faces x0,y0,x1,y1.
  coda  <window> <annotated index>   rectified cam0 image, GT boxes of the window CSV projected with the CODa os1 -> cam0 matrix
  doals <scene> <annotated index>    LiDAR scan (top view, 20 m) with the dynamic labels, no image
  jrdb  <sequence> <frame> <camera>  camera image with the 2D person labels of JRDB
usage: export_platform_public.py coda|doals|jrdb ... --out x.npz [--png x.png] [--faces ...] [--scan]"""
import argparse, json, sys
from pathlib import Path
import numpy as np, pandas as pd
from PIL import Image
J = Path(__file__).resolve().parents[3]; sys.path[:0] = [str(J / 'eval')]
SD = Path('/media/duccio/KINGSTON/datasets_SINS'); D = SD / 'derived'
ap = argparse.ArgumentParser(); ap.add_argument('kind'); ap.add_argument('a'); ap.add_argument('i', type=int); ap.add_argument('cam', nargs='?', default='0')
ap.add_argument('--out'); ap.add_argument('--png'); ap.add_argument('--faces', nargs='*', default=[]); ap.add_argument('--crop', help='x0,y0,x1,y1'); ap.add_argument('--min-h', type=float, default=0, help='draw only GT boxes at least this high [px] (every head is pixelated anyway)')
ap.add_argument('--scan', action='store_true', help='only list the frames with many visible people')
A = ap.parse_args()


def pixelate(img, b, block=14):
    h, w = img.shape[:2]; x0, y0, x1, y1 = [int(round(v)) for v in b]; x0, y0, x1, y1 = max(0, x0), max(0, y0), min(w, x1), min(h, y1)
    if x1 - x0 < 2 or y1 - y0 < 2: return
    im = Image.fromarray(img[y0:y1, x0:x1]); img[y0:y1, x0:x1] = np.asarray(im.resize((max(1, (x1 - x0) // block), max(1, (y1 - y0) // block)), Image.BILINEAR).resize((x1 - x0, y1 - y0), Image.NEAREST))


def save(img, boxes, cls, heads, title):
    faces = np.array([[float(v) for v in s.split(',')] for s in A.faces]).reshape(-1, 4)
    for b in [*heads, *faces]: pixelate(img, b)
    k = [i for i, b in enumerate(boxes) if b[3] - b[1] >= A.min_h]; boxes = np.array([boxes[i] for i in k], float).reshape(-1, 4); cls = [cls[i] for i in k]
    if A.crop:
        x0, y0, x1, y1 = [int(v) for v in A.crop.split(',')]; img = img[y0:y1, x0:x1].copy(); boxes = boxes - [x0, y0, x0, y0]
    np.savez_compressed(A.out, image=img, boxes=np.array(boxes).reshape(-1, 4), cls=np.array(cls), faces=np.zeros((0, 4)), title=title)
    if A.png: Image.fromarray(img).save(A.png)
    print('saved', A.out, 'boxes', len(boxes))


if A.kind == 'coda':
    from rosbags.highlevel import AnyReader
    from scipy.spatial.transform import Rotation as R
    import re, yaml
    g = json.load(open(D / f'coda_windows/coda{A.a}_gt.json')); df = pd.read_csv(D / f'coda_windows/coda{A.a}_gt.csv'); df = df[df.track_id >= 0]; seq = g['seq']
    c = yaml.safe_load(open(SD / f'CODa/calibrations/{seq}/calib_os1_to_cam0.yaml')); P = np.array(c['projection_matrix']['data']).reshape(3, 4); Tbv = np.array(g['T_base_velodyne']); Tbv = np.vstack([Tbv, [0, 0, 0, 1]])[:4]
    odo = []
    with AnyReader([D / f'coda_windows/coda{A.a}_odom']) as r:
        for co, t, raw in r.messages([x for x in r.connections if x.topic == '/odometry/filtered']):
            m = r.deserialize(raw, co.msgtype); p, q = m.pose.pose.position, m.pose.pose.orientation; T = np.eye(4); T[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); T[:3, 3] = [p.x, p.y, p.z]; odo.append((m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, T))
    ot = np.array([o[0] for o in odo])

    def project(t):
        Tvo = np.linalg.inv(odo[int(np.argmin(abs(ot - t)))][1] @ Tbv); B, Cc = [], []
        for q in df[df.t_ns == t].itertuples():
            co, s = np.cos(q.yaw), np.sin(q.yaw); X = np.array([[q.x + co * a * q.l - s * b * q.w, q.y + s * a * q.l + co * b * q.w, q.z + e * q.h, 1] for a in (-.5, .5) for b in (-.5, .5) for e in (-.5, .5)])
            v = P @ Tvo @ X.T
            if (v[2] < 0.7).any() or q.npts < 5: continue
            uv = v[:2] / v[2]; b = [*uv.min(1), *uv.max(1)]
            if b[2] < 0 or b[3] < 0 or b[0] > 1224 or b[1] > 1024: continue
            B.append([b[0], b[1], b[2], b[3]]); Cc.append(q._12)
        return B, Cc
    if A.scan:
        n = [(sum(x[3] - x[1] > 90 for x in project(t)[0]), len(set(project(t)[1])), k) for k, t in enumerate(g['annotated_t_ns']) if k % 10 == 0]; print(A.a, sorted(n, reverse=True)[:6]); sys.exit()
    t = g['annotated_t_ns'][A.i]; fr = g['annotated_frames'][A.i]; B, Cc = project(t)
    f = next((SD / f'CODa/2d_rect/cam0/{seq}').glob(f'2d_rect_cam0_{seq}_{fr}.*')); img = np.array(Image.open(f).convert('RGB'))
    heads = [(b[0] - 4, b[1] - 0.12 * (b[3] - b[1]), b[2] + 4, b[1] + 0.35 * (b[3] - b[1])) for b, x in zip(B, Cc) if x == 'Pedestrian']
    print(f.name, Cc); save(img, B, ['person' if x == 'Pedestrian' else x.lower() for x in Cc], heads, '(b) CODa')
elif A.kind == 'jrdb':
    L = SD / 'JRDB/train_dataset_with_activity'; lb = json.load(open(L / f'labels/labels_2d/{A.a}_image{A.cam}.json'))['labels']; hd = json.load(open(L / f'labels/labels_2d_head/{A.a}_image{A.cam}.json')); ids = {x['file_name'].split('/')[-1]: x['id'] for x in hd['images']}
    if A.scan: print(sorted([(sum(o['box'][3] > 120 for o in v), k) for k, v in lb.items()], reverse=True)[:6]); sys.exit()
    k = f'{A.i:06d}.jpg'; img = np.array(Image.open(L / f'images/image_{A.cam}/{A.a}/{k}').convert('RGB')); xy = lambda b: [b[0], b[1], b[0] + b[2], b[1] + b[3]]
    B = [xy(o['box']) for o in lb[k]]; H = [xy(o['bbox']) for o in hd['annotations'] if o['image_id'] == ids.get(k)]; print('head labels', len(H)); H = [(b[0] - 5, b[1] - 5, b[2] + 5, b[3] + 5) for b in H] + [(b[0], b[1], b[2], b[1] + 0.3 * (b[3] - b[1])) for b in B]
    save(img, B, ['person'] * len(B), H, '(d) JRDB')
elif A.kind == 'doals':
    from rosbags.highlevel import AnyReader
    g = json.load(open(D / f'final_inputs/doals/{A.a}_doals_gt.json')); q = g['annotated'][A.i]
    with AnyReader([D / f'final_inputs/doals/{A.a}']) as r:
        for c, t, raw in r.messages([x for x in r.connections if 'PointCloud2' in x.msgtype]):
            m = r.deserialize(raw, c.msgtype)
            if m.header.stamp.sec * 10**9 + m.header.stamp.nanosec == q['t_ns']: break
        else: sys.exit('scan not found')
    o = {f.name: f.offset for f in m.fields}; a = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step); X = np.stack([a[:, o[k]:o[k] + 4].copy().view(np.float32)[:, 0] for k in 'xyz'], 1)
    dyn = np.zeros(len(X), bool); dyn[np.array(q['indices'])] = True; z = X[:, 2] + g['sensor_height_m']; rr = np.hypot(X[:, 0], X[:, 1]); ok = np.isfinite(X).all(1) & (rr > 0.5) & (rr < 20) & ((z > 0.15) & (z < 2.2) | dyn)
    np.savez_compressed(A.out, points=X[ok].astype(np.float32), dyn=dyn[ok], title='(c) DOALS'); print('saved', A.out, 'points', ok.sum(), 'dynamic', int((dyn & ok).sum()), 't_ns', q['t_ns'])
