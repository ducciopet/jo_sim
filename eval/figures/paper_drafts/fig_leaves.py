#!/usr/bin/env python3
"""fig:leaves (5/12/2026, laptop session). Mask -> leaf -> refined object, from a REAL SINS v2 replay (lab profile
lab_ucar1lccbma_v2, frozen cfg md5 as final_v2/cfg) of the local lab validation bag 20260910_124939_validation_lab, odometry
from make_odom.sh (GLIM+EKF). Run bag: bags/fig_leaves/run_v2 (not committed, 11 GB).
Panels: (a) colour image with the YOLO instance mask (yolo_seg_track detected_image); (b) top view: LiDAR scan near the person
(grey), LiDAR objects before fusion (dashed boxes, /sins/dbscan_detector/lidar/detections3d) and the leaf = depth points inside
the mask (/sins/front_camera/semantic_leaves); (c) top view: fused objects after the leaf refinement
(/sins/dbscan_detector/fused/detections3d + fused/clusters). usage: fig_leaves.py [stamp_ns]"""
import sys, math, io, numpy as np
from pathlib import Path
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MP
from rosbags.highlevel import AnyReader
from PIL import Image
BAG = Path(__file__).resolve().parents[3] / 'bags/fig_leaves/run_v2'
ST = int(sys.argv[1]) if len(sys.argv) > 1 else 1789044594337379883   # one of the 4 leaf frames where fused != LiDAR boxes
def stamp(m): return m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
def corners(b):
    q = b.center.orientation; y = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); c, s = math.cos(y), math.sin(y)
    x0, y0, l, w = b.center.position.x, b.center.position.y, b.size.x, b.size.y
    return np.array([(x0+c*a*l/2-s*bb*w/2, y0+s*a*l/2+c*bb*w/2) for a, bb in ((1, 1), (-1, 1), (-1, -1), (1, -1))])
def xyz(m, extra=None):
    a = np.frombuffer(m.data, dtype=np.uint8).reshape(-1, m.point_step); f = {x.name: x.offset for x in m.fields}
    P = np.c_[[a[:, f[k]:f[k]+4].copy().view(np.float32).ravel() for k in 'xyz']].T
    if extra: return P, a[:, f[extra]:f[extra]+4].copy().view(np.float32).ravel()
    return P
want = {'/front_camera/camera/color/image_raw/compressed': 'img', '/yolo_seg_track/front_camera/instance_masks': 'mask', '/sins/front_camera/semantic_leaves': 'leaf',
        '/sins/dbscan_detector/lidar/detections3d': 'L', '/sins/dbscan_detector/fused/detections3d': 'F',
        '/sins/dbscan_detector/fused/clusters': 'FC', '/sins/lidar/processed': 'scan'}
best = {}
with AnyReader([BAG]) as r:
    cs = [c for c in r.connections if c.topic in want]
    for con, t, raw in r.messages(connections=cs, start=ST - int(0.5e9), stop=ST + int(0.5e9)):
        m = r.deserialize(raw, con.msgtype); k = want[con.topic]; d = abs(stamp(m) - ST)
        if k not in best or d < best[k][0]: best[k] = (d, m)
M = {k: v[1] for k, v in best.items()}
R = float(sys.argv[2]) if len(sys.argv) > 2 else 1.3
FC, di = xyz(M['FC'], 'det_idx')
plt.rcParams.update({'font.size': 8, 'font.family': 'sans-serif'})
COL = ['#d62728', '#1f77b4', '#9467bd', '#ff7f0e']
fig, ax = plt.subplots(1, 3, figsize=(6.86, 2.35), gridspec_kw=dict(width_ratios=[1.45, 1, 1]))
img = np.asarray(Image.open(io.BytesIO(bytes(M['img'].data))).convert('RGB')).astype(float) / 255
mk = M['mask']; lab = np.frombuffer(bytes(mk.data), dtype=np.int32).reshape(mk.height, mk.width)
if lab.shape != img.shape[:2]: lab = np.asarray(Image.fromarray(lab).resize((img.shape[1], img.shape[0]), Image.NEAREST))
leaf, tid = xyz(M['leaf'], 'track_id'); tids = sorted(set(int(t) for t in tid))
cmap = {t: COL[i % len(COL)] for i, t in enumerate(tids)}
for t, cc in cmap.items():
    sel = lab == t; rgb = np.array(matplotlib.colors.to_rgb(cc)); img[sel] = 0.45 * img[sel] + 0.55 * rgb
ax[0].imshow(img); ax[0].axis('off'); ax[0].set_title('(a) mask', fontsize=8)
c = leaf[:, :2].mean(0)
scan = xyz(M['scan']); scan = scan[np.hypot(*(scan[:, :2] - c).T) < R]
for a, ttl in ((ax[1], '(b) leaf'), (ax[2], '(c) refined')):
    a.scatter(*scan[:, :2].T, s=1, c='0.75', lw=0); a.set_aspect('equal'); a.set_xlim(c[0]-R, c[0]+R); a.set_ylim(c[1]-R, c[1]+R)
    a.set_xticks([]); a.set_yticks([]); a.set_title(ttl, fontsize=8)
    a.plot([c[0]-R+0.2, c[0]-R+1.2], [c[1]-R+0.25]*2, 'k-', lw=1.2); a.text(c[0]-R+0.7, c[1]-R+0.35, '1 m', ha='center', fontsize=7)
for t, cc in cmap.items(): ax[1].scatter(*leaf[tid == t, :2].T, s=2, c=cc, lw=0)
for d in M['L'].detections:
    P = corners(d.bbox)
    if np.hypot(*(P.mean(0) - c)) < R: ax[1].add_patch(MP(P, fill=False, ec='0.2', ls='--', lw=0.9))
from matplotlib.path import Path as MPath
for j, d in enumerate(M['F'].detections):
    P = corners(d.bbox)
    if np.hypot(*(P.mean(0) - c)) >= R: continue
    inside = MPath(P).contains_points(leaf[:, :2]); cc = '0.45'
    if inside.sum() >= 8:
        t = int(np.bincount(tid[inside].astype(int)).argmax()); cc = cmap.get(t, '0.45')
    ax[2].add_patch(MP(P, fc=matplotlib.colors.to_rgba(cc, 0.18), ec=cc, lw=1.2))
    pts = FC[di == j, :2]
    if len(pts): ax[2].scatter(*pts.T, s=2, c=cc, lw=0)
fig.tight_layout(pad=0.3); out = Path(__file__).with_suffix('')
fig.savefig(str(out) + '.pdf'); fig.savefig(str(out) + '.png', dpi=200)
print({k: v[0] / 1e6 for k, v in best.items()}, 'leaf pts', len(leaf), 'range %.1f m' % np.hypot(*c))
