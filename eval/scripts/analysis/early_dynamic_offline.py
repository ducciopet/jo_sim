#!/usr/bin/env python3
"""Earlier dynamic label out of the camera view, first-order offline estimate on the PS2 dev runs (22/12), e4 and e3.
A track published static (never in the obstacle output), unclassified, outside the camera bearings, is added as dynamic once it has met
the motion conditions for S consecutive ticks: speed >= 0.25, person size gate, net from first output >= max(0.3, 0.5 L), net over the last
1 s >= 0.5 x speed x time over at least E s, speed std <= 0.5 x mean. Variants 'S<ticks>E<s>'; 'A' = also inside the view.
NOT exact: the published centre replaces the raw detection, and the feedback on the sticky state and on the pair split is missing.
-> eval/results/dev/early_dynamic_offline/<variant>/<order>/*.json"""
import io, contextlib, json, os, sys, itertools, statistics as st
from collections import defaultdict
from multiprocessing import Pool
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval')]
import coda_eval as C
from harness.ros_io import load_obstacles, load_odometry, typestore, stamp_ns
from rosbags.highlevel import AnyReader
O = Path('eval/results/dev/early_dynamic_offline'); W = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); K = range(1, 6)
if len(sys.argv) > 1 and sys.argv[1] == 'companion':   # C = only beside a track published dynamic within 2 m, velocity difference <= 0.5 m/s
    VAR = {'C1E.5': (1, .5, 0), 'C2E.5': (2, .5, 0), 'C2E.3': (2, .3, 0)}; COMP = True
else: VAR = {'S1E.5': (1, .5, 0), 'S2E.5': (2, .5, 0), 'S3E.5': (3, .5, 0), 'S2E.3': (2, .3, 0), 'S3E.3': (3, .3, 0), 'S2E.5A': (2, .5, 1)}; COMP = False
nm = lambda w, k: f"PS2{'' if k == 1 else 'r' + str(k)}_{w}.json"


def bearings():
    """1-99 percentile of the robot bearings of the annotated rows in view, all dev windows (the cameras are fixed on the robot)."""
    B = []
    for w in W:
        c = json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/{nm(w, 1)}'))['config']; od = load_odometry(c['odom']); g = pd.read_csv(c['gt'], keep_default_na=False); g = g[g.in_fov.astype(str) == 'True']
        t = g.t_ns.to_numpy() / 1e9; b = np.arctan2(g.y.astype(float).to_numpy() - np.interp(t, od[:, 0], od[:, 2]), g.x.astype(float).to_numpy() - np.interp(t, od[:, 0], od[:, 1])) - np.interp(t, od[:, 0], np.unwrap(od[:, 3])); B.append((b + np.pi) % (2 * np.pi) - np.pi)
    return np.percentile(np.concatenate(B), [1, 99])


def one(job):
    w, k = job; c = json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/{nm(w, k)}'))['config']; base = load_obstacles(c['run']); od = load_odometry(c['odom'])
    lo, hi = BEAR
    H = defaultdict(list); add = {v: [] for v in VAR}; run = defaultdict(int); uy = np.unwrap(od[:, 3])
    with AnyReader([Path(c['run'])], default_typestore=typestore()) as r:
        for x, _, raw in r.messages([x for x in r.connections if x.topic == '/sins/tracker/tracks']):
            m = r.deserialize(raw, x.msgtype); ns = stamp_ns(m.header); t = ns / 1e9; rx, ry, ra = np.interp(t, od[:, 0], od[:, 1]), np.interp(t, od[:, 0], od[:, 2]), np.interp(t, od[:, 0], uy)
            dy = np.array([(d.bbox.center.position.x, d.bbox.center.position.y, d.results[0].pose.pose.position.x, d.results[0].pose.pose.position.y) for d in m.detections if d.results[0].hypothesis.class_id == 'dynamic']).reshape(-1, 4)
            for d in m.detections:
                p, s, v = d.bbox.center.position, d.bbox.size, d.results[0].pose.pose.position; L, B = max(s.x, s.y), min(s.x, s.y); sp = float(d.results[0].hypothesis.score); h = H[d.id]; h.append((t, p.x, p.y, sp))
                z = [a for a in h[-15:] if a[0] >= t - 1]; el = t - z[0][0]; q = np.array([a[3] for a in h[-5:]])
                good = sp >= .25 and abs(L - .5) < .8 and abs(B - .5) < .8 and abs(s.z - 1.7) < 1 and np.hypot(p.x - h[0][1], p.y - h[0][2]) >= max(.3, .5 * L) and np.hypot(p.x - z[0][1], p.y - z[0][2]) >= .5 * sp * el and q.std() <= .5 * q.mean()
                a = (np.arctan2(p.y - ry, p.x - rx) - ra + np.pi) % (2 * np.pi) - np.pi; inside = lo <= a <= hi
                for E in (.3, .5):
                    run[d.id, E] = run[d.id, E] + 1 if good and el >= E else 0
                if COMP and not np.any((np.hypot(dy[:, 0] - p.x, dy[:, 1] - p.y) <= 2) & (np.hypot(dy[:, 2] - v.x, dy[:, 3] - v.y) <= .5)): continue
                for n, (S, E, A) in VAR.items():
                    if d.results[0].hypothesis.class_id == 'static' and len(d.results) == 1 and run[d.id, E] >= S and (A or not inside):
                        add[n].append(dict(t_ns=ns, track_id=int(d.id.split('_')[-1]), x=p.x, y=p.y, z=p.z, l=s.x, w=s.y, h=s.z, yaw=0., vx=v.x, vy=v.y, vz=0., state='dynamic', score=0., **{'class': ''}))
    p, f, tp = base; p = p[p.track_id != C.EMPTY_FRAME_ID] if False else p
    for n, rows in add.items():
        full = {r['t_ns'] for r in rows}; q = p[~((p.track_id == C.EMPTY_FRAME_ID) & p.t_ns.isin(full))]; q = C.make_tracks(q.to_dict('records') + rows) if rows else p; C.load_obstacles = lambda *a, q=q: (q, f, tp)
        for order in ('joint', 'before'):
            sys.argv = ['x', '--run', c['run'], '--gt', c['gt'], '--odom', c['odom'], '--ignore-undefined', '--ignore-order', order, '--out', str(O / n / order / nm(w, k))]
            with contextlib.redirect_stdout(io.StringIO()): C.main()


if __name__ == '__main__':
    BEAR = bearings(); print('view bearings [deg]', np.degrees(BEAR).round(1))
    with Pool(14) as pool: list(pool.imap_unordered(one, itertools.product(W, K)))
    e = lambda m: m['fp'] + m['fn'] + m['idsw']; M = lambda p: json.load(open(p))['metrics']['full']; f = open(O / ('summary_companion.txt' if COMP else 'summary.txt'), 'w')
    for order, ref in (('joint', 'e4/PS2/e3'), ('before', 'coda/PS2/e3')):
        a = {j: M(f'eval/results/dev/pairsplit2_aw/{ref}/{nm(*j)}') for j in itertools.product(W, K)}; g = sum(a[w, 1]['num_gt'] for w in W)
        for n in VAR:
            b = {j: M(O / n / order / nm(*j)) for j in a}; d = {j: e(b[j]) - e(a[j]) for j in a}
            s = f"{order:6s} {n:7s} MOTA {100 * (1 - sum(map(e, a.values())) / 5 / g):.2f} -> {100 * (1 - sum(map(e, b.values())) / 5 / g):.2f} better {sum(x < 0 for x in d.values())} worse {sum(x > 0 for x in d.values())} | " + ' '.join(f"{c} {sum(b[j][c] - a[j][c] for j in a) / 5:+.1f}" for c in ('fp', 'fn', 'idsw')) + ' | per window ' + ' '.join(f"{w}:{st.mean(d[w, k] for k in K):+.0f}" for w in W); print(s); f.write(s + '\n')
