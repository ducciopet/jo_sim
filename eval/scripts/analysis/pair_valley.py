#!/usr/bin/env python3
"""Feasibility of a geometric split of side-by-side walkers (lab_queue s.105) from the raw LiDAR, no run needed.
For CODa windows: every annotated frame, every pair of moving GT pedestrians <= MAXD m apart ("pair"), and every moving
GT pedestrian with no other GT agent within 2.0 m ("single"). Points of the scan (odom frame via the window's odometry +
T_base_velodyne, 0.2-2.0 m above base_link) within 3 m of the GT centre, 0.1 m voxel centroids (lidar_processed_voxel_size),
DBSCAN with the G0 range-adaptive eps (0.18 m at the robot -> 0.45 m at 15 m, min_points 8, isotropic: approximation of
the detector, which also widens eps vertically); the cluster is the one holding the point nearest the GT centre (<= 0.4 m).
A pair is "merged" when both centres fall in the same cluster. For each: the footprint width across the PCA
long axis... i.e. the PCA long-axis extent (what a detector sees without GT), and the rackCut-style valley ratio on that
axis (5 cm bins, emptiest bin between >= 0.25 m sides / mean per-bin count of the thinner side). Reports the distributions,
and for a grid of (min_width, valley_ratio) the share of pair frames that would be cut and of single frames that would be cut.
usage: pair_valley.py OUTDIR [windows...]"""
import sys, json
from pathlib import Path
import numpy as np, pandas as pd
from rosbags.highlevel import AnyReader
from sklearn.cluster import DBSCAN
sys.path[:0] = ['eval']
from harness.ros_io import load_odometry
W = Path('/mnt/nas-imperatore/datasets_SINS/derived/coda_windows')
OUT = Path(sys.argv[1]); WS = sys.argv[2:] or ['coda10_w4', 'coda16_w1', 'coda10_w2', 'coda0_w3']
MAXD, R, BIN, MINPART, MINPTS = 1.2, 0.45, 0.05, 0.25, 15


def profile(p):
    """p: (n,2) xy. -> long-axis extent, short extent, valley ratio (inf = no admissible cut), cut position."""
    c = p.mean(0); q = p - c
    ev, V = np.linalg.eigh(np.cov(q.T)); u = V[:, 1]
    s = q @ u; s = s - s.min(); Wd = s.max(); sh = q @ V[:, 0]
    nb = max(1, int(np.ceil(Wd / BIN))); h = np.bincount(np.minimum((s / BIN).astype(int), nb - 1), minlength=nb)
    cum = np.concatenate([[0], np.cumsum(h)]); kmin = int(np.ceil(MINPART / BIN)); best = np.inf
    for k in range(kmin, nb - kmin):
        nl, nr = cum[k], cum[nb] - cum[k + 1]
        if nl < MINPTS or nr < MINPTS: continue
        side = min(nl / k, nr / (nb - k - 1)); r = h[k] / max(side, 1e-9)
        best = min(best, r)
    return Wd, sh.max() - sh.min(), best


rows = []
for w in WS:
    gt = pd.read_csv(W / f'{w}_gt.csv', keep_default_na=False); gt = gt[gt['track_id'] != -1]
    for c in ('x', 'y', 'z'): gt[c] = gt[c].astype(float)
    T = np.array(json.load(open(W / f'{w}_gt.json'))['T_base_velodyne'])
    odom = load_odometry(str(W / f'{w}_odom'))
    # speed per GT row (1 s centred difference) for "moving"
    sp = {}
    for i, g in gt.sort_values('t_ns').groupby('track_id'):
        t = g['t_ns'].to_numpy() / 1e9; x = g['x'].to_numpy(); y = g['y'].to_numpy()
        for j in range(len(t)):
            a = np.searchsorted(t, t[j] - 0.5); b = min(len(t) - 1, np.searchsorted(t, t[j] + 0.5))
            sp[(int(g['t_ns'].iloc[j]), int(i))] = np.hypot(x[b] - x[a], y[b] - y[a]) / max(t[b] - t[a], 1e-3)
    by_t = {int(t): g for t, g in gt.groupby('t_ns')}
    with AnyReader([W / w]) as r:
        con = [c for c in r.connections if c.topic == '/velodyne_points']
        for c, ts, raw in r.messages(connections=con):
            m = r.deserialize(raw, c.msgtype); tn = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
            g = by_t.get(tn)
            if g is None:
                continue
            a = np.frombuffer(m.data, np.float32).reshape(-1, m.point_step // 4)[:, :3]
            a = a[np.isfinite(a).all(1)]
            pb = a @ T[:3, :3].T + T[:3, 3]
            pb = pb[(pb[:, 2] > 0.2) & (pb[:, 2] < 2.0)]
            tt = tn / 1e9; ox, oy, oyaw = (np.interp(tt, odom[:, 0], odom[:, k]) for k in (1, 2, 3))
            cy, sy = np.cos(oyaw), np.sin(oyaw)
            P = np.c_[ox + cy * pb[:, 0] - sy * pb[:, 1], oy + sy * pb[:, 0] + cy * pb[:, 1]]
            ped = g[g['class'] == 'Pedestrian']
            mv = [(int(i), x, y) for i, x, y in zip(ped['track_id'], ped['x'], ped['y']) if sp.get((tn, int(i)), 0) > 0.3]
            allxy = g[['x', 'y']].to_numpy()
            for ii, (i, x, y) in enumerate(mv):
                dd = np.hypot(allxy[:, 0] - x, allxy[:, 1] - y)
                rng = np.hypot(x - ox, y - oy)
                single = (dd > 1e-6).sum() == (dd > 2.0).sum()
                partners = [(j, x2, y2) for (j, x2, y2) in mv[ii + 1:] if np.hypot(x2 - x, y2 - y) <= MAXD]
                if not single and not partners:
                    continue
                Q = P[np.hypot(P[:, 0] - x, P[:, 1] - y) < 3.0]
                if len(Q) < 2 * MINPTS:
                    continue
                Q = pd.DataFrame(Q).groupby([np.floor(Q[:, 0] / 0.1), np.floor(Q[:, 1] / 0.1)]).mean().to_numpy()
                eps = 0.18 + (0.45 - 0.18) * min(rng / 15.0, 1.0)
                lab = DBSCAN(eps=eps, min_samples=8).fit_predict(Q)
                def cl(xx, yy):
                    d = np.hypot(Q[:, 0] - xx, Q[:, 1] - yy); k = int(np.argmin(d))
                    return lab[k] if d[k] <= 0.4 and lab[k] >= 0 else None
                ca = cl(x, y)
                if ca is None:
                    continue
                C = Q[lab == ca]
                if single and len(C) >= 2 * MINPTS:
                    Wd, Sd, v = profile(C); rows.append(dict(w=w, t=tn, kind='single', a=i, b=-1, d=np.nan, rng=rng, n=len(C), W=Wd, S=Sd, valley=v, merged=False))
                for (j, x2, y2) in partners:
                    cb = cl(x2, y2)
                    if cb is None or cb != ca or len(C) < 2 * MINPTS:
                        rows.append(dict(w=w, t=tn, kind='pair_separate', a=i, b=j, d=np.hypot(x2 - x, y2 - y), rng=rng, n=len(C), W=np.nan, S=np.nan, valley=np.nan, merged=False))
                        continue
                    Wd, Sd, v = profile(C); rows.append(dict(w=w, t=tn, kind='pair', a=i, b=j, d=np.hypot(x2 - x, y2 - y), rng=rng, n=len(C), W=Wd, S=Sd, valley=v, merged=True))
    print(w, 'done', flush=True)
df = pd.DataFrame(rows); OUT.mkdir(parents=True, exist_ok=True); df.to_csv(OUT / 'pair_valley.csv.gz', index=False)
L = []; p = lambda s: (L.append(str(s)), print(s))
p(df.groupby(['w', 'kind']).size().unstack().to_string())
df = df[df.kind != 'pair_separate']
p('\nlong-axis extent W (m) quantiles'); p(df.groupby('kind')['W'].quantile([.05, .25, .5, .75, .95]).unstack().round(2).to_string())
p('\nvalley ratio quantiles (inf = no admissible cut)'); p(df.replace(np.inf, 9).groupby('kind')['valley'].quantile([.1, .25, .5, .75, .9]).unstack().round(2).to_string())
p('\nshare cut (W >= minW and valley <= ratio): pair / single')
for mw in (0.8, 0.9, 1.0, 1.1, 1.2):
    for vr in (0.2, 0.35, 0.5):
        cut = (df.W >= mw) & (df.valley <= vr)
        p(f'minW {mw} ratio {vr}: pair {cut[df.kind == "pair"].mean():.1%}  single {cut[df.kind == "single"].mean():.1%}')
(OUT / 'pair_valley.log').write_text('\n'.join(L) + '\n')
