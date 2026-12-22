#!/usr/bin/env python3
"""Moving agents out of the camera view that PS2 misses with NO published track within 1 m (22/12, CODa DEV, 5 reps): is there a detection?
Input fn_kinds_22dec/rows.csv.gz (own = none) + /sins/dbscan_detector/fused/detections3d. d = horizontal distance to the detection BOX (0 = inside).
  own       centre within 0.5 m, box shorter than 1.3 m: detected, so the tracker has not published it (unconfirmed or judged still)
  merged    inside (0.2 m) a detection box, of which: +agent another annotated agent is in the same box, +big box >= 1.3 m long, +off otherwise
  beside    a box within 0.2-1 m
  nothing   no box within 1 m
-> eval/results/dev/fn_kinds_22dec/no_track_movers{.csv.gz,.txt}"""
import json, os, sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval')]
from harness.ros_io import typestore, stamp_ns, load_odometry, yaw_from_quat
from rosbags.highlevel import AnyReader
O = Path('eval/results/dev/fn_kinds_22dec'); Q = pd.read_csv(O / 'rows.csv.gz'); Q = Q[(Q.state == 'dynamic') & (Q.in_fov.astype(str) == 'False') & (Q.own == 'none')]


def gap(B, x, y):
    dx, dy = x - B[:, 0], y - B[:, 1]; c, s = np.cos(B[:, 5]), np.sin(B[:, 5])
    return np.hypot(np.maximum(abs(c * dx + s * dy) - B[:, 2] / 2, 0), np.maximum(abs(-s * dx + c * dy) - B[:, 3] / 2, 0))


def one(job):
    (w, k), q = job; c = json.load(open(f"eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2{'' if k == 1 else 'r' + str(k)}_{w}.json"))['config']; od = load_odometry(c['odom'])
    g = pd.read_csv(c['gt'], keep_default_na=False); t0 = g.t_ns.min() / 1e9; g = g[g['class'] != '']; g['t'] = g.t_ns / 1e9; G = {int(i): v.sort_values('t')[['t', 'x', 'y', 'z', 'h']].to_numpy(float) for i, v in g.groupby('track_id')}
    F = {}
    with AnyReader([Path(c['run'])], default_typestore=typestore()) as r:
        for x, _, b in r.messages([x for x in r.connections if x.topic == '/sins/dbscan_detector/fused/detections3d']):
            m = r.deserialize(b, x.msgtype); fid = m.header.frame_id
            F[stamp_ns(m.header) / 1e9] = np.array([(d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size.x, d.bbox.size.y, d.bbox.size.z, yaw_from_quat(d.bbox.center.orientation), d.bbox.center.position.z) for d in m.detections]).reshape(-1, 7)
    ts = np.array(sorted(F)); out = []; uy = np.unwrap(od[:, 3])
    for a in q.itertuples():
        tt = t0 + a.t; t = ts[max(np.searchsorted(ts, tt + 1e-6, side='right') - 1, 0)]; B = F[t].copy(); at = lambda i: np.array([np.interp(t, G[i][:, 0], G[i][:, j]) for j in (1, 2, 3, 4)]); X = at(a.id); rx, ry, ra = np.interp(t, od[:, 0], od[:, 1]), np.interp(t, od[:, 0], od[:, 2]), np.interp(t, od[:, 0], uy)
        if fid not in ('odom', ''):       # robot-frame detections -> odom
            u, v = B[:, 0].copy(), B[:, 1].copy(); B[:, 0] = rx + np.cos(ra) * u - np.sin(ra) * v; B[:, 1] = ry + np.sin(ra) * u + np.cos(ra) * v; B[:, 5] += ra
        d = gap(B, X[0], X[1]) if len(B) else np.array([99.]); i = int(np.argmin(d)); L = max(B[i, 2:4]) if len(B) else 0; cen = np.hypot(B[:, 0] - X[0], B[:, 1] - X[1]) if len(B) else np.array([99.]); j = int(np.argmin(cen))
        oth = [o for o in G if o != a.id and G[o][0, 0] <= t <= G[o][-1, 0]]; near = min([np.hypot(*(at(o)[:2] - X[:2])) for o in oth], default=99.)
        if cen[j] <= .5 and max(B[j, 2:4]) < 1.3: kind = 'own'
        elif d[i] <= .2: kind = 'merged+agent' if any(gap(B[i:i + 1], *at(o)[:2])[0] <= .2 for o in oth) else 'merged+big' if L >= 1.3 else 'merged+off'
        else: kind = 'beside' if d[i] <= 1 else 'nothing'
        out.append((w, k, a.t, a.id, a.cls, a.npts, a.since, kind, round(float(d[i]), 2), round(float(L), 2), round(float(B[i, 4]), 2) if len(B) else 0, round(np.hypot(X[0] - rx, X[1] - ry), 1), round(float(near), 2), fid))
    return out


if __name__ == '__main__':
    with Pool(12) as p: D = pd.DataFrame([r for x in p.imap_unordered(one, list(Q.groupby(['w', 'k']))) for r in x], columns='w k t id cls npts since kind gap L h range near fid'.split())
    D.to_csv(O / 'no_track_movers.csv.gz', index=False); f = open(O / 'no_track_movers.txt', 'w'); pd.set_option('display.width', 200); P = D[D.cls == 'Pedestrian']; R = lambda x: (x / 5).round(1)
    for h, x in (('all: class x kind', R(D.groupby(['cls', 'kind']).size().unstack(fill_value=0))), ('pedestrians: window x kind', R(P.groupby(['w', 'kind']).size().unstack(fill_value=0))), ('pedestrians: medians', P.groupby('kind')[['npts', 'since', 'gap', 'L', 'h', 'range', 'near']].median().round(2)),
                 ('pedestrians: LiDAR points x kind', R(P.groupby([pd.cut(P.npts, [-1, 5, 20, 50, 200, 1e6]), 'kind'], observed=False).size().unstack(fill_value=0))),
                 ('largest pedestrians', P.groupby(['w', 'id']).agg(n=('t', lambda q: len(q) / 5), reps=('k', 'nunique'), t0=('t', 'min'), t1=('t', 'max'), npts=('npts', 'median'), range=('range', 'median'), near=('near', 'median'), L=('L', 'median'), kinds=('kind', lambda q: (q.value_counts() / 5).head(4).to_dict())).sort_values('n', ascending=False).head(16))):
        s = f'\n## {h} (rows per rep unless medians)\n{x.to_string()}'; print(s); f.write(s + '\n')
    print('frame', D.fid.unique(), 'total', len(D) / 5, 'pedestrians', len(P) / 5, 'outside 16_w1', (P.w != '16_w1').sum() / 5)
