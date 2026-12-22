#!/usr/bin/env python3
"""Moving agents out of the camera view that PS2 misses although a track published static lies within 0.5 m (22/12, CODa DEV, 5 reps).
Input fn_kinds_22dec/rows.csv.gz + /sins/tracker/tracks. For each such miss, the state of that track and the first dynamic-label
condition that fails, RECONSTRUCTED from the published centre/size/speed (the tracker tests the raw detection, so this is close, not exact):
  young   published < 5 ticks (5 confirm ticks out of view)      size    |size - (0.5,0.5,1.7)| over (0.8,0.8,1.0)
  slow    KF speed < 0.25 m/s                                     net     moved < max(0.3, 0.5 x footprint) from its first output
  consist net over the last 1 s < 0.5 x speed x time              unsteady speed std > 0.5 x mean over 5 ticks
  other   all of these pass (debounce, point shift veto, disocclusion: not visible in the outputs)
-> eval/results/dev/fn_kinds_22dec/static_movers{.csv.gz,.txt}"""
import json, os, sys
from collections import defaultdict
from multiprocessing import Pool
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval')]
from harness.ros_io import typestore, stamp_ns
from rosbags.highlevel import AnyReader
O = Path('eval/results/dev/fn_kinds_22dec'); Q = pd.read_csv(O / 'rows.csv.gz'); Q = Q[(Q.state == 'dynamic') & (Q.in_fov.astype(str) == 'False') & (Q.own == 'static')]


def one(job):
    (w, k), q = job; c = json.load(open(f"eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2{'' if k == 1 else 'r' + str(k)}_{w}.json"))['config']
    g = pd.read_csv(c['gt'], keep_default_na=False); t0 = g.t_ns.min() / 1e9; g = g[g['class'] != '']; g['t'] = g.t_ns / 1e9; G = {int(i): v.sort_values('t')[['t', 'x', 'y']].to_numpy(float) for i, v in g.groupby('track_id')}
    H = defaultdict(list); F = {}
    with AnyReader([Path(c['run'])], default_typestore=typestore()) as r:
        for x, _, b in r.messages([x for x in r.connections if x.topic == '/sins/tracker/tracks']):
            m = r.deserialize(b, x.msgtype); t = stamp_ns(m.header) / 1e9; F[t] = []
            for d in m.detections:
                p, s = d.bbox.center.position, d.bbox.size; e = (t, p.x, p.y, max(s.x, s.y), min(s.x, s.y), s.z, float(d.results[0].hypothesis.score), d.results[0].hypothesis.class_id, len(d.results) > 1); H[d.id].append(e); F[t].append((d.id, len(H[d.id]) - 1))
    ts = np.array(sorted(F)); out = []
    for a in q.itertuples():
        tt = t0 + a.t; f = F[ts[max(np.searchsorted(ts, tt + 1e-6, side='right') - 1, 0)]]; gg = G[a.id]; gx, gy = np.interp(tt, gg[:, 0], gg[:, 1]), np.interp(tt, gg[:, 0], gg[:, 2])
        i, n = min(f, key=lambda z: np.hypot(H[z[0]][z[1]][1] - gx, H[z[0]][z[1]][2] - gy)); h = H[i]; e = h[n]
        v = np.hypot(np.interp(tt + .5, gg[:, 0], gg[:, 1]) - np.interp(tt - .5, gg[:, 0], gg[:, 1]), np.interp(tt + .5, gg[:, 0], gg[:, 2]) - np.interp(tt - .5, gg[:, 0], gg[:, 2]))
        net = np.hypot(e[1] - h[0][1], e[2] - h[0][2]); w1 = [z for z in h[:n + 1] if z[0] >= e[0] - 1]; el = e[0] - w1[0][0]; n1 = np.hypot(e[1] - w1[0][1], e[2] - w1[0][2]); sp = np.array([z[6] for z in h[max(0, n - 4):n + 1]])
        dyn = [z[0] for z in h if z[7] == 'dynamic']
        why = 'young' if n < 5 else 'size' if abs(e[3] - .5) >= .8 or abs(e[4] - .5) >= .8 or abs(e[5] - 1.7) >= 1. else 'slow' if e[6] < .25 else 'net' if net < max(.3, .5 * e[3]) else 'consist' if el < .5 or n1 < .5 * e[6] * el else 'unsteady' if sp.std() > .5 * sp.mean() else 'other'
        out.append((w, k, a.t, a.id, a.cls, a.npts, a.since, i, n, round(v, 2), round(e[6], 2), round(e[3], 2), round(e[4], 2), round(e[5], 2), round(net, 2), why, 'before' if dyn and dyn[0] < e[0] else 'after' if dyn else 'never', round(np.hypot(e[1] - gx, e[2] - gy), 2)))
    return out


if __name__ == '__main__':
    with Pool(12) as pool: D = pd.DataFrame([r for x in pool.imap_unordered(one, list(Q.groupby(['w', 'k']))) for r in x], columns='w k t id cls npts since trk ticks gt_speed kf_speed L W h net why dyn dist'.split())
    D.to_csv(O / 'static_movers.csv.gz', index=False); f = open(O / 'static_movers.txt', 'w'); D['ped'] = D.cls.eq('Pedestrian'); pd.set_option('display.width', 200)
    R = lambda x: (x / 5).round(1)
    for h, x in (('window x reason', R(D.groupby(['w', 'why']).size().unstack(fill_value=0))), ('reason x pedestrian', R(D.groupby(['why', 'ped']).size().unstack(fill_value=0))), ('pedestrians: reason x when else dynamic', R(D[D.ped].groupby(['why', 'dyn']).size().unstack(fill_value=0))),
                 ('pedestrians: medians', D[D.ped].groupby('why')[['gt_speed', 'kf_speed', 'L', 'W', 'h', 'net', 'ticks', 'npts', 'dist']].median().round(2)), ('pedestrians: reason x agents (window, id)', D[D.ped].groupby('why').apply(lambda q: q.groupby(['w', 'id']).ngroups)),
                 ('largest agents', D.groupby(['w', 'id', 'cls']).agg(n=('t', lambda q: len(q) / 5), why=('why', lambda q: q.value_counts().head(3).to_dict()), v=('gt_speed', 'median'), kf=('kf_speed', 'median'), L=('L', 'median'), h=('h', 'median')).sort_values('n', ascending=False).head(14))):
        s = f'\n## {h}\n{x.to_string()}'; print(s); f.write(s + '\n')
    print('total per rep', len(D) / 5)
