#!/usr/bin/env python3
"""V7e (user 14/12): video of a person track that slides onto a low object next to the person (CODa 16_w1 rep 1, person 18).
Left: CODa stereo left camera. Middle: SLG (gated cut), right: B0, bird's-eye, centred on the person, LiDAR points coloured by height.
  black square = the person (filled title tag 'in camera FOV' / 'out of FOV'); grey squares = other annotated agents
  circles + id = published tracks (SLG blue / B0 orange), with a 2 s trail; red x = that arm's fused detections
One frame per LiDAR scan (10 Hz), video at 5 fps (half speed).
usage: video_lost_track.py <gid> <t_start_s> <t_end_s>  -> eval/results/dev/scanleaf/video_person<gid>_16w1.mp4"""
import subprocess, sys, tempfile
from pathlib import Path
import numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'eval')); sys.path.insert(0, str(REPO / 'eval/scripts/analysis'))
from plot_lost_episode import data   # noqa
from harness.ros_io import load_odometry, typestore   # noqa
from rosbags.highlevel import AnyReader   # noqa
W = Path('/mnt/nas-imperatore/datasets_SINS/derived/coda_windows')
gid, ta, tb = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
S, B = data('SLG'), data('B0'); g0 = S['grid'][0]
odom = load_odometry(str(W / 'coda16_w1_odom'))
raw = pd.read_csv(W / 'coda16_w1_gt.csv', keep_default_na=False); raw = raw[raw.track_id != -1]


def cloud(m):
    f = {x.name: x.offset for x in m.fields}; a = np.frombuffer(m.data, dtype=np.uint8).reshape(-1, m.point_step)
    xyz = np.stack([a[:, f[n]:f[n] + 4].copy().view(np.float32)[:, 0] for n in 'xyz'], 1); return xyz[np.isfinite(xyz).all(1)]


imgs = []
with AnyReader([W / 'coda16_w1_stereo'], default_typestore=typestore()) as r:
    c = [c for c in r.connections if c.topic == '/stereo_camera/camera/color/image_raw']
    for cc, ts, rm in r.messages(c):
        t = ts / 1e9 - g0
        if ta - 0.1 <= t <= tb + 0.1:
            m = r.deserialize(rm, cc.msgtype); im = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[::4, ::4]; imgs.append((t, im.copy()))
it = np.array([x[0] for x in imgs])
tmp = Path(tempfile.mkdtemp(dir='/tmp/claude-1000/-home-duccio-Desktop-jo-sim-sins/6b5f28fe-4bd1-41ab-95fb-b1ee18ac2c62/scratchpad')); n = 0
trail = {'SLG': {}, 'B0': {}}
with AnyReader([W / 'coda16_w1'], default_typestore=typestore()) as r:
    c = [c for c in r.connections if c.topic == '/velodyne_points']
    for cc, ts, rm in r.messages(c):
        tt = ts / 1e9; t = tt - g0
        if t < ta or t > tb: continue
        p = cloud(r.deserialize(rm, cc.msgtype)); i = int(np.argmin(np.abs(odom[:, 0] - tt))); x0, y0, yw = odom[i, 1:4]
        cy, sy = np.cos(yw), np.sin(yw); g = np.c_[x0 + cy * p[:, 0] - sy * p[:, 1], y0 + sy * p[:, 0] + cy * p[:, 1], p[:, 2]]
        gi = int(np.argmin(np.abs(S['grid'] - tt))); P = [q for q in S['G'][gi] if q[0] == gid]
        rr = raw[raw.track_id == gid]; k = int(np.argmin(np.abs(rr.t_ns.to_numpy() / 1e9 - tt)))
        if not P: continue
        px, py = P[0][1], P[0][2]; inf = str(rr.in_fov.iloc[k]) == 'True'
        fig = plt.figure(figsize=(16, 5.6)); ax0 = fig.add_axes([0.01, 0.08, 0.3, 0.84])
        if len(it): ax0.imshow(imgs[int(np.argmin(np.abs(it - t)))][1])
        ax0.axis('off'); ax0.set_title(f'stereo left camera   t = {t:.1f} s', fontsize=10)
        sel = np.hypot(g[:, 0] - px, g[:, 1] - py) < 5.5
        for j, (d, name, col) in enumerate(((S, 'SLG (gated cut)', 'tab:blue'), (B, 'B0', 'tab:orange'))):
            ax = fig.add_axes([0.33 + j * 0.33, 0.08, 0.31, 0.84])
            ax.scatter(g[sel, 0], g[sel, 1], c=g[sel, 2], s=4, cmap='viridis', vmin=-1.6, vmax=1.5)
            for q in d['G'][gi]:
                ax.plot(q[1], q[2], 's', ms=15, mfc='none', mec='k' if q[0] == gid else '0.55', mew=2 if q[0] == gid else 1.2)
            ix = np.searchsorted(d['DT'], tt + 1e-6) - 1
            for b in (d['DB'][ix] if ix >= 0 else []):
                if np.hypot(b[0] - px, b[1] - py) < 5.5: ax.plot(b[0], b[1], 'x', color='tab:red', ms=8, mew=2)
            po = d['po']; tsu = np.unique(po.t_ns.to_numpy()) / 1e9; jj = np.searchsorted(tsu, tt + 1e-6) - 1
            key = 'SLG' if j == 0 else 'B0'
            if jj >= 0 and tt - tsu[jj] < 0.3:
                q = po[(po.t_ns / 1e9 - tsu[jj]).abs() < 1e-4]
                for o in q.itertuples():
                    trail[key].setdefault(o.track_id, []).append((tt, o.x, o.y))
                    if np.hypot(o.x - px, o.y - py) < 5.5:
                        ax.plot(o.x, o.y, 'o', mfc='none', mec=col, ms=13, mew=2.2); ax.text(o.x + 0.2, o.y + 0.2, f'#{o.track_id}', color=col, fontsize=9, weight='bold')
            for tid, L in trail[key].items():
                L2 = [(a_, b_) for t_, a_, b_ in L if tt - t_ <= 2.0]
                if len(L2) > 1 and np.hypot(L2[-1][0] - px, L2[-1][1] - py) < 6: ax.plot(*zip(*L2), '-', color=col, lw=1.2, alpha=0.7)
            ax.set_xlim(px - 5, px + 5); ax.set_ylim(py - 5, py + 5); ax.set_aspect('equal'); ax.grid(alpha=0.3)
            ax.set_title(f'{name}   person {gid}: ' + ('IN camera FOV' if inf else 'out of camera FOV'), fontsize=10, color='k' if inf else '0.35')
        fig.savefig(tmp / f'f{n:04d}.png', dpi=80); plt.close(fig); n += 1
out = REPO / f'eval/results/dev/scanleaf/video_person{gid}_16w1.mp4'
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', '5', '-i', str(tmp / 'f%04d.png'), '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2',
                '-c:v', 'libx264', '-pix_fmt', 'yuv420p', str(out)], check=True)
print(out, n, 'frames')
