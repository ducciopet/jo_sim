#!/usr/bin/env python3
"""Where the false negatives of PS2 are (22/12), CODa DEV windows, 5 reps, e4, 'full' level; counts equal the scored JSONs.
One row per FN and grid frame: GT state, in camera view, class, time since the GT row's agent was first scored, and
own = what the tracker published (/sins/tracker/tracks) nearest to it: 'pub' a D/PD output within 1 m (match lost to another agent),
'static' a track published static within 0.5 m, 'near' any track within 0.5-1 m, 'none'. Suppressed still tracks are not published, so
they fall in 'none'. -> eval/results/dev/fn_kinds_22dec/{rows.csv.gz,summary.txt}"""
import argparse, json, os, sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval')]
import coda_eval as C
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry, typestore, stamp_ns
from rosbags.highlevel import AnyReader
W = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); O = Path('eval/results/dev/fn_kinds_22dec')


def one(job):
    w, k = job; d = json.load(open(f"eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2{'' if k == 1 else 'r' + str(k)}_{w}.json")); c = argparse.Namespace(**d['config'])
    od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(c.run, c.topic)[0]; p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c)
    cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False); grid = make_grid(gt, cfg)
    raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != '']; fv = {(int(t), int(i)): (str(f) == 'True', q, int(float(n))) for t, i, f, q, n in zip(raw.t_ns, raw.track_id, raw.in_fov, raw['class'], raw.npts)}
    T = {}
    with AnyReader([Path(c.run)], default_typestore=typestore()) as r:
        for x, _, b in r.messages([x for x in r.connections if x.topic == '/sins/tracker/tracks']):
            m = r.deserialize(b, x.msgtype); T[stamp_ns(m.header)] = [(q.bbox.center.position.x, q.bbox.center.position.y, q.results[0].hypothesis.class_id) for q in m.detections]
    ts = np.array(sorted(T)); gst = np.sort(gt[gt.x.notna()].t_ns.unique()); first = {}; out = []; n = tot = 0
    for tt, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
        P = gate(tt, G, P); mg = {i for i, _, _ in _match(G, P, c.match_dist)[0]}; tr = T[ts[max(np.searchsorted(ts / 1e9, tt + 1e-6, side='right') - 1, 0)]]
        for i, g in enumerate(G):
            first.setdefault(g[0], tt); tot += 1
            if i in mg: continue
            s = int(fr[max(np.searchsorted(fr / 1e9, tt + 1e-6, side='right') - 1, 0)]); f = fv.get((s, int(g[0])), (None, '?', -1))
            dd = sorted((np.hypot(a - g[1], b - g[2]), z) for a, b, z in tr); own = 'pub' if any(q <= 1 and z != 'static' for q, z in dd) else 'static' if any(q <= .5 for q, _ in dd) else 'near' if any(q <= 1 for q, _ in dd) else 'none'
            out.append((w, k, round(tt - grid[0], 1), int(g[0]), g[3], f[0], f[1], f[2], round(tt - first[g[0]], 1), own))
    assert len(out) == d['metrics']['full']['fn'], (job, len(out), d['metrics']['full']['fn'])
    return out


if __name__ == '__main__':
    with Pool(12) as pool: D = pd.DataFrame([r for x in pool.imap_unordered(one, [(w, k) for w in W for k in range(1, 6)]) for r in x], columns='w k t id state in_fov cls npts since own'.split())
    O.mkdir(parents=True, exist_ok=True); D.to_csv(O / 'rows.csv.gz', index=False); f = open(O / 'summary.txt', 'w'); pd.set_option('display.width', 200)
    D['big'] = D.cls.isin(['Bike', 'Scooter', 'Pedestrian']).map({True: '', False: 'vehicle/other'}).where(~D.cls.isin(['Bike', 'Scooter']), 'bike/scooter').replace('', 'pedestrian'); D['rack'] = D.w.eq('16_w1')
    for h, x in (('window', D.groupby('w').size()), ('16_w1? x state x in view', D.groupby(['rack', 'state', 'in_fov'], dropna=False).size()), ('without 16_w1: state x view x class x own', D[~D.rack].groupby(['state', 'in_fov', 'big', 'own'], dropna=False).size().unstack(fill_value=0)),
                 ('without 16_w1, moving out of view: by time since first scored', D[~D.rack & (D.state == 'dynamic') & (D.in_fov == False)].assign(b=lambda q: pd.cut(q.since, [-1, .5, 1, 2, 5, 99])).groupby('b', observed=False).size()),
                 ('largest agents without 16_w1', D[~D.rack].groupby(['w', 'id', 'cls', 'state', 'in_fov']).agg(n=('t', 'size'), npts=('npts', 'median')).assign(n=lambda q: q.n).sort_values('n', ascending=False).head(14))):
        y = x.copy()
        if isinstance(y, pd.DataFrame) and 'n' in y: y['n'] = y.n / 5
        else: y = (y / 5).round(1)
        s = f'\n## {h} (FN per rep)\n{y.to_string()}'; print(s); f.write(s + '\n')
    print('total', len(D) / 5)
