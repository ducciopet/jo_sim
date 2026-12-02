#!/usr/bin/env python3
"""fig_sensors (real data): one LiDAR scan per dataset seen from above, in the robot frame (forward = up). Points that a camera sees are
coloured with the pixel of that camera's image (nearest frame in time); the rest stay grey (seen by the LiDAR only). Camera poses from the
bag's /tf_static, intrinsics from its camera_info. No ground truth and no SINS output: raw sensor data only.
usage: make_fig_sensors_bev.py <out.pdf>"""
import io, sys, math
from pathlib import Path
import numpy as np
from PIL import Image
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Wedge
from rosbags.highlevel import AnyReader
F = '/mnt/nas-imperatore/datasets_SINS/derived/'
SETS = [  # name, subtitle, bags, base frame candidates, camera topic prefixes, half-size [m], fraction of the sequence
    ('Laboratory', 'VLP-16 + D435 (RGB-D)', [F+'lab_qualisys/bags_benchmark/duccio_test_20260519_1950_0'], ['base_link'], ['/front_camera/camera/color'], 8, float(__import__('os').environ.get('LABF', 0.3))),
    ('CODa', 'OS1-128 + stereo pair + ZED', [F+'coda_windows/coda0_w1', F+'coda_windows/coda0_w1_stereo'], ['base_link'], ['/front_camera/camera/color', '/stereo_camera/camera/color'], 22, 0.5),
    ('KITTI', 'HDL-64E + colour camera', [F+'final_inputs/kitti/0001'], ['base_link'], ['/cam2/camera/color'], 30, 0.4),
    ('JRDB', '2 x VLP-16 + 5 colour cameras', [F+'final_inputs/jrdb/'+__import__('os').environ.get('JSEQ', 'tressider2')], ['base_link'], ['/cam0/camera/color', '/cam2/camera/color', '/cam4/camera/color', '/cam6/camera/color', '/cam8/camera/color'], 12, float(__import__('os').environ.get('JF', 0.5))),
    ('DOALS', 'OS1-64, no camera', [F+'final_inputs/doals/hauptgebaeude_1'], ['base_link'], [], 20, 0.5),
]
def qmat(q, t):
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [t.x, t.y, t.z]; return T
def cloud_xyz(m):
    f = {x.name: x.offset for x in m.fields}; a = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)
    p = np.stack([a[:, f[k]:f[k]+4].copy().view(np.float32)[:, 0] for k in 'xyz'], 1); return p[np.isfinite(p).all(1) & (np.abs(p).sum(1) > 0.1)]
def image_rgb(m):
    if hasattr(m, 'format'):
        return np.asarray(Image.open(io.BytesIO(bytes(m.data))).convert('RGB'))
    I = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
    return I[:, :, ::-1] if m.encoding.startswith('bgr') else I
def load(bags, cams, frac):
    edges = {}; info = {}; clouds = []; imgs = {c: [] for c in cams}
    with AnyReader([Path(b) for b in bags]) as r:
        t0, t1 = r.start_time, r.end_time; tt = t0 + frac*(t1-t0)
        for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic == '/tf_static']):
            for tr in r.deserialize(raw, c.msgtype).transforms: edges[tr.child_frame_id] = (tr.header.frame_id, qmat(tr.transform.rotation, tr.transform.translation))
        for cam in cams:
            ci = [c for c in r.connections if c.topic == cam + '/camera_info']
            for c, t, raw in r.messages(connections=ci): info[cam] = r.deserialize(raw, c.msgtype); break
        cl = [c for c in r.connections if c.topic == '/velodyne_points']
        for c, t, raw in r.messages(connections=cl, start=int(tt)):
            clouds.append((t, r.deserialize(raw, c.msgtype))); break
        tc = clouds[0][0]
        for cam in cams:
            ic = [c for c in r.connections if c.topic in (cam + '/image_raw', cam + '/image_raw/compressed')]
            for c, t, raw in r.messages(connections=ic, start=int(tc - 1e8)):
                imgs[cam] = (t, r.deserialize(raw, c.msgtype)); break
    return edges, info, clouds[0][1], imgs
def T_root(edges, frame):
    T = np.eye(4); f = frame
    while f in edges: p, M = edges[f]; T = M @ T; f = p
    return f, T
def panel(ax, name, sub, bags, bases, cams, H, frac):
    edges, info, cloud, imgs = load(bags, cams, frac)
    rootL, TL = T_root(edges, cloud.header.frame_id)
    P = cloud_xyz(cloud); Pb = (TL @ np.c_[P, np.ones(len(P))].T).T[:, :3]
    keep = (np.abs(Pb[:, 0]) < H) & (np.abs(Pb[:, 1]) < H) & (Pb[:, 2] > Pb[:, 2].min() - 1)
    Pb = Pb[keep]; col = np.tile([0.80, 0.81, 0.84], (len(Pb), 1)); seen = np.zeros(len(Pb), bool); hf = []
    for cam in cams:
        m = info[cam]; rootC, TC = T_root(edges, m.header.frame_id)
        assert rootC == rootL, (rootC, rootL)
        Pc = (np.linalg.inv(TC) @ np.c_[Pb, np.ones(len(Pb))].T).T[:, :3]
        fx, cx, fy, cy = m.k[0], m.k[2], m.k[4], m.k[5]
        z = Pc[:, 2]; ok = z > 0.3; u = np.full(len(Pc), -1.0); v = u.copy()
        u[ok] = fx*Pc[ok, 0]/z[ok] + cx; v[ok] = fy*Pc[ok, 1]/z[ok] + cy
        inb = ok & (u >= 0) & (u < m.width) & (v >= 0) & (v < m.height)
        if cam in imgs and imgs[cam]:
            I = image_rgb(imgs[cam][1])
            if I.shape[1] != m.width: s = I.shape[1]/m.width; uu, vv = (u*s).astype(int), (v*s).astype(int)
            else: uu, vv = u.astype(int), v.astype(int)
            c_ = I[np.clip(vv[inb], 0, I.shape[0]-1), np.clip(uu[inb], 0, I.shape[1]-1)] / 255.0
            m_ = c_.mean(1, keepdims=True); c_ = np.clip(m_ + 1.6*(c_ - m_), 0, 1)   # real pixel colour, saturation x1.6
            col[inb] = np.clip(0.85*c_, 0, 1)
        seen |= inb
        d = TC[:3, :3] @ np.array([0, 0, 1.0]); yaw = math.degrees(math.atan2(d[1], d[0]))
        h = math.degrees(2*math.atan(m.width/2/fx)); hf.append((yaw, h, TC[:2, 3]))
    o = np.argsort(seen)   # seen points drawn on top
    sz = np.where(seen[o], 3.0 if H < 10 else 1.4, 0.6 if H < 10 else 0.22)
    ax.scatter(-Pb[o, 1], Pb[o, 0], s=sz, c=col[o], linewidths=0, rasterized=True)
    grid = np.arange(0, 360, 0.5); cov = np.zeros(len(grid), bool)
    for yaw, h, _ in hf: cov |= np.abs((grid - yaw + 180) % 360 - 180) <= h/2
    for yaw, h, xy in (hf if cov.mean() < 0.99 else []):   # FOV edges (not drawn for a full ring), forward = up (plot x = -y_base, plot y = x_base)
        ax.add_patch(Wedge((-xy[1], xy[0]), H*1.5, 90+yaw-h/2, 90+yaw+h/2, fc=(0.88, 0.54, 0.0, 0.035), ec=(0.88, 0.54, 0.0, 0.9), lw=0.8))
    ax.plot(0, 0, marker=(3, 0, 0), ms=7, color='k')
    ax.set_xlim(-H, H); ax.set_ylim(-H, H); ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
    for s_ in ax.spines.values(): s_.set_color('0.8')
    sb = 5 if H < 10 else (10 if H < 25 else 20)
    ax.plot([H*0.92-sb, H*0.92], [-H*0.9]*2, color='k', lw=1.5); ax.text(H*0.92-sb/2, -H*0.84, f'{sb} m', ha='center', va='bottom', fontsize=6.5, bbox=dict(fc='white', ec='none', alpha=0.85, pad=0.5))
    grid = np.arange(0, 360, 0.5); cov = np.zeros(len(grid), bool)
    for yaw, h, _ in hf: cov |= np.abs((grid - yaw + 180) % 360 - 180) <= h/2
    cover = cov.mean()*360
    ax.set_title(f'{name}', fontsize=9, fontweight='bold', pad=19)
    ax.text(0.5, 1.065, sub, transform=ax.transAxes, ha='center', va='bottom', fontsize=6.5, color='0.35')
    ax.text(0.5, 1.0, (f'cameras see {cover/3.6:.0f}% of 360°' if hf else 'no camera: LiDAR only'), transform=ax.transAxes, ha='center', va='bottom', fontsize=6.5, color=(0.75, 0.42, 0.0))
    return len(Pb), int(seen.sum())
plt.rcParams['font.family'] = 'sans-serif'
fig, axs = plt.subplots(1, 5, figsize=(7.48, 2.15))
ONLY = __import__('os').environ.get('ONLY')
for ax, s in zip(axs, SETS):
    if ONLY and s[0] != ONLY: ax.axis('off'); continue
    print(s[0], panel(ax, *s))
plt.subplots_adjust(left=0.005, right=0.995, top=0.80, bottom=0.075, wspace=0.04)
fig.text(0.5, 0.012, 'Coloured: point seen by a camera, in its pixel colour.   Grey: seen by the LiDAR only.   Orange lines: camera field of view.   Triangle: sensor, forward up.', ha='center', va='bottom', fontsize=6.5, color='0.3')
out = sys.argv[1]; fig.savefig(out, dpi=400); fig.savefig(out.replace('.pdf', '.png'), dpi=200)
