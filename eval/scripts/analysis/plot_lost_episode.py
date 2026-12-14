#!/usr/bin/env python3
"""V7e (user 14/12: "mostrami lo scivolo"): bird's-eye view of person tracks lost for a few ticks out of the camera FOV on CODa 16_w1
(rep 1). Picks the SLG episodes (lost_group_tracks.json) whose track sits farthest from the person's own detection, and draws the same
person and time window for B0 next to it. Frame: global odom (m). Window: 3 s before to 1.5 s after the first lost tick.
  black line/dots  GT person (filled = in camera FOV, hollow = out)      grey  other GT persons
  blue             the person's own track T on /sins/tracker/tracks (all ticks); big blue = published on the obstacle topic;
                   arrows = published velocity x 0.5 s
  red x            fused detections (detector output) within 3 m of the person; red ring = first lost tick
-> eval/results/dev/scanleaf/lost_episode_16w1.png"""
import argparse, json, re, sys
from pathlib import Path
import numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'eval')); sys.path.insert(0, str(REPO / 'eval/scripts/analysis'))
import displaced_diag as D   # noqa
from lost_group_tracks import tracks   # noqa
from person_misses import boxes   # noqa
from harness.metrics import EvalConfig, make_grid, sample_gt   # noqa
from harness.ros_io import load_obstacles, load_odometry   # noqa
from harness.tracks import objects   # noqa


def data(arm):
    c = '16_w1'; run = D.RUN / arm / '16_w1_r1' / f'{arm}_v2_coda{c}'
    a = argparse.Namespace(**D.BASE); a.gt = str(D.W / f'coda{c}_gt.csv'); a.odom = str(D.W / f'coda{c}_odom'); a.run = str(run)
    a.coda_root = '/mnt/nas-imperatore/datasets_SINS/CODa'
    odom = load_odometry(a.odom); gt, ign, frames, _ = D.CE.build_gt(a.gt, odom, a)
    pred, _, _ = load_obstacles(a.run, None); pred, _, _ = D.CE.filter_pred(pred, ign, frames, odom, D.CE.odom_ground_z(a.odom), a)
    cfg = EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False); grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg)
    raw = pd.read_csv(a.gt, keep_default_na=False); raw = raw[raw.track_id != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    fov = {i: (g.t_ns.to_numpy() / 1e9, (g.in_fov.astype(str) == 'True').to_numpy()) for i, g in raw.sort_values('t_ns').groupby('track_id')}
    TT, TB = tracks(run); DT, DB = boxes(run, '/sins/dbscan_detector/fused/detections3d')
    return dict(grid=grid, G=G, cls=cls, fov=fov, po=objects(pred), TT=TT, TB=TB, DT=DT, DB=DB)


def own_track_at(d, gid, t):
    """the published track matched nearest to the GT person just before t (B0: its own id for that person)"""
    po = d['po']; best = None
    for tg, gts in zip(d['grid'], d['G']):
        if tg > t or tg < t - 3: continue
        g = [q for q in gts if q[0] == gid]
        if not g: continue
        s = po[(po.t_ns / 1e9 - tg).abs() < 0.06]
        if len(s):
            dd = np.hypot(s.x - g[0][1], s.y - g[0][2]); i = int(np.argmin(dd))
            if dd.iloc[i] < 1.0: best = int(s.track_id.iloc[i])
    return best


def panel(ax, d, gid, T, t0, title):
    w0, w1 = t0 - 3.0, t0 + 1.5; P = None
    for tg, gts in zip(d['grid'], d['G']):
        if not (w0 <= tg <= w1): continue
        for g in gts:
            if d['cls'].get(g[0]) != 'Pedestrian': continue
            if g[0] == gid:
                ft, fv = d['fov'][gid]; inf = fv[int(np.argmin(np.abs(ft - tg)))]
                ax.plot(g[1], g[2], 'o', ms=4, mfc='k' if inf else 'none', mec='k', zorder=3)
                if abs(tg - t0) < 0.051: P = (g[1], g[2])
            else: ax.plot(g[1], g[2], '.', color='0.65', ms=3, zorder=1)
    if P is None: return
    xs = [(TB[T][0], TB[T][1]) for tt, TB in zip(d['TT'], d['TB']) if w0 <= tt <= w1 and T in TB]
    if xs: ax.plot(*zip(*xs), '-', color='tab:blue', lw=1, zorder=2)
    po = d['po']; s = po[(po.track_id == T) & (po.t_ns / 1e9 >= w0) & (po.t_ns / 1e9 <= w1)]
    ax.plot(s.x, s.y, 'o', color='tab:blue', ms=6, alpha=0.6, zorder=2)
    for r in s.iloc[::3].itertuples(): ax.annotate('', (r.x + 0.5 * r.vx, r.y + 0.5 * r.vy), (r.x, r.y), arrowprops=dict(arrowstyle='->', color='tab:blue', lw=0.8))
    for tt, B in zip(d['DT'], d['DB']):
        if w0 <= tt <= w1:
            for b in B:
                if np.hypot(b[0] - P[0], b[1] - P[1]) < 3: ax.plot(b[0], b[1], 'x', color='tab:red', ms=4, alpha=0.5, zorder=1)
    ax.plot(*P, 'o', ms=16, mfc='none', mec='tab:red', mew=1.5, zorder=4)
    ax.set_xlim(P[0] - 3.5, P[0] + 3.5); ax.set_ylim(P[1] - 3.5, P[1] + 3.5); ax.set_aspect('equal'); ax.grid(alpha=0.3)
    ax.set_title(title, fontsize=8)


def main():
    R = json.load(open(REPO / 'eval/results/dev/scanleaf/lost_group_tracks.json'))
    E = [e for r in R if r['arm'] == 'SLG' and r['k'] == 1 for e in r['episodes'] if e['kind'] == 'gone' and e['ticks'] >= 3]
    S, B = data('SLG'), data('B0')
    # distance of T's last tracks position to the person at the lost tick
    def gap(e):
        ix = np.searchsorted(S['TT'], e['t'] + 1e-6) - 1
        while ix >= 0 and e['track'] not in S['TB'][ix]: ix -= 1
        gi = int(np.argmin(np.abs(S['grid'] - e['t']))); g = [q for q in S['G'][gi] if q[0] == e['gid']]
        return np.hypot(S['TB'][ix][e['track']][0] - g[0][1], S['TB'][ix][e['track']][1] - g[0][2]) if ix >= 0 and g else 0
    E = sorted(E, key=gap, reverse=True)[:4]
    fig, axs = plt.subplots(len(E), 2, figsize=(7.5, 3.6 * len(E)))
    for row, e in zip(np.atleast_2d(axs), E):
        tb = own_track_at(B, e['gid'], e['t'])
        panel(row[0], S, e['gid'], e['track'], e['t'], f"SLG  person {e['gid']}  track #{e['track']}  t={e['t'] - S['grid'][0]:.1f} s  lost {e['ticks']} ticks")
        if tb is not None: panel(row[1], B, e['gid'], tb, e['t'], f"B0  same person, same time  track #{tb}")
        else: row[1].set_title('B0: no matched track for this person before t', fontsize=8)
    fig.tight_layout(); o = REPO / 'eval/results/dev/scanleaf/lost_episode_16w1.png'; fig.savefig(o, dpi=130); print(o)


if __name__ == '__main__':
    main()
