#!/usr/bin/env python3
"""V7e (user 14/12): raw LiDAR points around a lost person (CODa 16_w1, rep 1) at 4 instants, B0 and SLG tracks on top.
Points: the window bag's LiDAR cloud at the scan nearest the instant, rotated/translated with /odometry/filtered (x, y, yaw) into
the global frame (no lever arm), within 3 m of the person, coloured by height. Black square = GT person box, grey = other GT;
blue o = SLG published obstacles (id), orange diamond = B0 published obstacles (id); red x = SLG fused detections.
usage: plot_lost_points.py <gid> <t_rel_s> <slg_track> <b0_track>   -> eval/results/dev/scanleaf/lost_points_<gid>_<t>.png"""
import sys
from pathlib import Path
import numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'eval')); sys.path.insert(0, str(REPO / 'eval/scripts/analysis'))
from plot_lost_episode import data   # noqa
from harness.ros_io import load_odometry, typestore   # noqa
from rosbags.highlevel import AnyReader   # noqa
W = Path('/mnt/nas-imperatore/datasets_SINS/derived/coda_windows')
gid, trel, TS, TB0 = int(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
S, B = data('SLG'), data('B0'); t0 = S['grid'][0] + trel
odom = load_odometry(str(W / 'coda16_w1_odom'))
raw = pd.read_csv(W / 'coda16_w1_gt.csv', keep_default_na=False); raw = raw[raw.track_id != -1]
inst = [t0 - 1.2, t0 - 0.8, t0 - 0.4, t0, t0 + 0.4, t0 + 0.8]
clouds = {}
with AnyReader([W / 'coda16_w1'], default_typestore=typestore()) as r:
    cs = [c for c in r.connections if c.msgtype == 'sensor_msgs/msg/PointCloud2']
    print('cloud topics', [c.topic for c in cs])
    for c, ts, rawm in r.messages(cs[:1]):
        tt = ts / 1e9
        for k, ti in enumerate(inst):
            if abs(tt - ti) < 0.05 and k not in clouds:
                m = r.deserialize(rawm, c.msgtype); f = {x.name: x.offset for x in m.fields}
                a = np.frombuffer(m.data, dtype=np.uint8).reshape(-1, m.point_step)
                xyz = np.stack([a[:, f[n]:f[n] + 4].copy().view(np.float32)[:, 0] for n in 'xyz'], 1)
                clouds[k] = (tt, xyz[np.isfinite(xyz).all(1)])
fig, axs = plt.subplots(2, 3, figsize=(13, 8.5)); axs = axs.ravel()
for k, ax in enumerate(axs):
    if k not in clouds: continue
    tt, p = clouds[k]; i = int(np.argmin(np.abs(odom[:, 0] - tt))); x0, y0, yw = odom[i, 1:4]
    c, s = np.cos(yw), np.sin(yw); g = np.c_[x0 + c * p[:, 0] - s * p[:, 1], y0 + s * p[:, 0] + c * p[:, 1], p[:, 2]]
    gi = int(np.argmin(np.abs(S['grid'] - tt))); P = [q for q in S['G'][gi] if q[0] == gid]
    if not P: continue
    px, py = P[0][1], P[0][2]; sel = np.hypot(g[:, 0] - px, g[:, 1] - py) < 3
    sc = ax.scatter(g[sel, 0], g[sel, 1], c=g[sel, 2], s=3, cmap='viridis', vmin=np.percentile(g[sel, 2], 2), vmax=np.percentile(g[sel, 2], 98))
    gt = raw[(raw.t_ns / 1e9 - tt).abs() < 0.06]
    for q in S['G'][gi]:
        ax.plot(q[1], q[2], 's', ms=14, mfc='none', mec='k' if q[0] == gid else '0.6', mew=1.5)
    for d, mk, col, dy in ((S, 'o', 'tab:blue', 0.25), (B, 'D', 'tab:orange', -0.35)):
        po = d['po']; ts_ = np.unique(po.t_ns.to_numpy()) / 1e9; j = np.searchsorted(ts_, tt + 1e-6) - 1
        if j < 0: continue
        q = po[(po.t_ns / 1e9 - ts_[j]).abs() < 1e-4]
        for r_ in q.itertuples():
            if np.hypot(r_.x - px, r_.y - py) < 3:
                ax.plot(r_.x, r_.y, mk, mfc='none', mec=col, ms=11, mew=2); ax.text(r_.x + 0.15, r_.y + dy, f'#{r_.track_id}', color=col, fontsize=7)
    ix = np.searchsorted(S['DT'], tt + 1e-6) - 1
    for b in (S['DB'][ix] if ix >= 0 else []):
        if np.hypot(b[0] - px, b[1] - py) < 3: ax.plot(b[0], b[1], 'x', color='tab:red', ms=9, mew=2)
    ax.set_xlim(px - 3, px + 3); ax.set_ylim(py - 3, py + 3); ax.set_aspect('equal'); ax.grid(alpha=0.3)
    ax.set_title(f't = {tt - S["grid"][0]:.1f} s', fontsize=9)
fig.colorbar(sc, ax=axs, shrink=0.8, label='z (m)')
o = REPO / f'eval/results/dev/scanleaf/lost_points_{gid}_{trel:.1f}.png'; fig.savefig(o, dpi=120, bbox_inches='tight'); print(o)
