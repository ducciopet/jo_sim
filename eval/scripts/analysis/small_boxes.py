#!/usr/bin/env python3
"""LiDAR clusters dropped by min_box_volume 0.02 m3 (29/12): how many per scan, how many would stay if the largest VISIBLE FACE were judged instead of the volume, and how many of them lie on an annotated agent.
Face limit = face of the cube of the same volume, 0.02^(2/3) = 0.074 m2: nothing chosen on the data. One scan in 5, within 20 m of the robot. usage (evaluation container): small_boxes.py <replay dir> <windows dir>"""
import sys; RD, D = sys.argv[1:3]; sys.argv = ['x', '/dev/null', RD, D, '/dev/null']
from notrack_cluster import dbscan
from notrack_stage import *
def one(w):
    g = pd.read_csv(f'{D}/coda{w}_gt.csv', keep_default_na=False); g = g[g['class'] != '']; num = 'x y z l w h yaw'.split(); g[num] = g[num].astype(float); G = {int(t): list(q.itertuples()) for t, q in g.groupby('t_ns')}; od = {}; cl = {}
    for k, m in reader(f'{RD}/{w}/bag', ['/sins/lidar/processed', '/odometry/filtered']):
        if k[1] == 'o': od[stamp_ns(m.header)] = np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])
        else: cl[stamp_ns(m.header)] = pc.read_points_numpy(m, field_names=('x', 'y', 'z')).astype(float)
    ot = np.array(sorted(od)); ts = sorted(set(cl) & set(G))[::5]; R = dict(w=w, scans=len(ts), kept_now=0, dropped=0, back=0, dropped_on_agent=0, back_on_agent=0, still_dropped_on_agent=0)
    for t in ts:
        P = cl[t]; o = od[int(ot[np.argmin(np.abs(ot - t))])]; P = P[np.hypot(*(P[:, :2] - o[:2]).T) < 21]; lab, _ = dbscan(P, o); s = np.argsort(lab, kind='stable'); u, i0 = np.unique(lab[s], return_index=True)
        for b, ix in zip(u, np.split(s, i0[1:])):
            if b < 0: continue
            Q = P[ix]; C = np.linalg.eigh(np.cov(Q[:, :2].T))[1]; e = np.ptp(Q[:, :2] @ C, axis=0); h = np.ptp(Q[:, 2]); v = e[0] * e[1] * h; c = Q.mean(0)
            if v >= .02: R['kept_now'] += 1; continue
            f = max(e.max() * h, e[0] * e[1]) >= .02 ** (2 / 3); ag = any(inside(c[None], a, .15)[0] for a in G[t] if abs(a.x - c[0]) < 4 and abs(a.y - c[1]) < 4); R['dropped'] += 1; R['back'] += f; R['dropped_on_agent'] += ag; R['back_on_agent'] += ag and f; R['still_dropped_on_agent'] += ag and not f
    return R
if __name__ == '__main__':
    pd.set_option('display.width', 200)
    with Pool(5) as P: A = pd.DataFrame(P.map(one, sorted(p.parent.name for p in Path(RD).glob('*/bag')), chunksize=1)).set_index('w')
    print(A.to_string()); T = A.sum(); print('per scan:', (T / T.scans).round(2).to_dict())
