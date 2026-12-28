#!/usr/bin/env python3
"""Two tracks on one agent: when the one published dynamic is lost, could the one that stays take its motion over? (28/12, dev windows; nothing in SINS)
Part 1, the cases of track_change.py whose heir already existed: in the ticks in which the donor coasts after its last right box, smallest distance donor prediction - heir, and whether the heir moves
with it. Part 2, every such handover in the windows, on agents or not: donor confirmed, dynamic at its last box, now unmatched; heir matched now, older than this tick, not dynamic, nearest within
0.6 m (track_inherit_motion_dist). 'moves with it' = the probation test already in SINS read backwards: over the last 0.5 s the heir's observed centre went at least half of donor speed x time,
and within 45 deg of the donor's direction. The place is judged with the annotation (1 m, moving agents). Part 3, e4 of arm b with the boxes of 'moves with it' added.
usage (evaluation container): motion_handover.py <PS2 json dir> <replays dir> <window,...> <cases csv> <out csv>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, WS, CS, OUT = sys.argv[1:6]; sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from harness.metrics import EvalConfig, evaluate, make_grid, sample_gt
from harness.ros_io import load_obstacles, load_odometry
DIST, BACK = .6, .5
def disp(X, t):   # observed displacement over the last BACK seconds
    q = X[(X.t <= t + 1e-6) & (X.t >= t - BACK - 1e-6) & (X.matched == 1)]
    return (q[['ox', 'oy']].iloc[-1].to_numpy() - q[['ox', 'oy']].iloc[0].to_numpy(), q.t.iloc[-1] - q.t.iloc[0]) if len(q) > 1 else (np.zeros(2), 0.)
def together(A, B, t, v):   # v = donor speed at its last box
    h, dt = disp(B, t); a, _ = disp(A, A[(A.matched == 1) & (A.t <= t)].t.max()); n = np.hypot(*h) * np.hypot(*a)
    return dt >= .25 and np.hypot(*h) >= .5 * v * dt and n > 0 and h @ a / n >= .7071
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c)
    cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None); grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg)
    L = pd.read_csv(f'{D}/{w}/b.csv', on_bad_lines='skip', low_memory=False); T = dict(list(L.groupby('id'))); by = dict(list(L.groupby('t'))); ts = np.array(sorted(by)); birth = L.groupby('id').t.min(); R = []; K = []; add = dict(gate={}, strict={})
    cs = pd.read_csv(CS); cs = cs[(cs.w == w) & cs.why.str.contains('heir')]
    for r in cs.itertuples():
        A, B = T[r.don], T[r.trk]; t0 = B.t.min() - r.born_after_ok; q = A[(A.t > t0 + 1e-6) & (A.matched == 0)]; m = B.set_index('t'); best = (np.nan, np.nan, False)
        for a in q.itertuples():
            if a.t in m.index and m.loc[a.t].matched == 1:
                d = np.hypot(a.x - m.loc[a.t].x, a.y - m.loc[a.t].y); v = A[(A.matched == 1) & (A.t <= a.t)].speed.iloc[-1]
                if not d >= best[0]: best = (d, a.t - t0, together(A, B, a.t, v))
        K.append(dict(w=w, id=r.id, don=r.don, trk=r.trk, rows=r.rows, why=r.why, lost_ticks=len(q), dist=best[0], after_ok=best[1], together=best[2], don_still_matched=int(((A.t > t0 + 1e-6) & (A.matched == 1)).sum())))
    done = set(); last = {}
    for t in ts:
        F = by[t]; prev = {}
        for a in F[(F.confirmed == 1) & (F.matched == 0)].itertuples():
            l = last.get(a.id)
            if l is None or l.status != 'dynamic' or t - l.t > 2.2: continue
            q = F[(F.matched == 1) & ~F.status.isin(['dynamic']) & (F.id != a.id)]; d = np.hypot(q.x - a.x, q.y - a.y)
            if q.empty or d.min() >= DIST: continue
            b = q.loc[d.idxmin()]
            if (a.id, b.id) in done or birth[b.id] >= t - 1e-6: continue
            tg = together(T[a.id], T[b.id], t, l.speed)
            if not tg and (a.id, b.id, 0) in done: continue
            done.add((a.id, b.id) if tg else (a.id, b.id, 0)); B = T[b.id]; X = B[(B.t >= t - 1e-6) & (B.matched == 1) & (B.t < t + 5)]; X = X[(X.status != 'dynamic').cummin()]; on = off = still = 0; pub = dict(gate=[0, 0, 0], strict=[0, 0, 0])   # boxes until it earns the label itself, 5 s at most
            for x in X.itertuples():
                if tg and x.size_ok and x.speed_ok: add['gate'][(x.t, x.id)] = x
                if tg and x.size_ok and x.motion_ev: add['strict'][(x.t, x.id)] = x
                k = int(np.argmin(np.abs(grid - x.t))); g = G[k]
                if abs(grid[k] - x.t) > .06: continue
                near = [e[3] for e in g if np.hypot(e[1] - x.x, e[2] - x.y) <= max(1., .5 * max(x.sx, x.sy))]
                on += 'dynamic' in near; still += bool(near) and 'dynamic' not in near; off += not near
                j = 0 if 'dynamic' in near else 1 if near else 2; pub['gate'][j] += bool(x.speed_ok and x.size_ok); pub['strict'][j] += bool(x.motion_ev and x.size_ok)
            R.append(dict(w=w, t=t, don=a.id, trk=b.id, dist=d.min(), lost_for=t - l.t, together=tg, status=b.status, v=l.speed, on_mover=on, on_still=still, on_nothing=off, **{f'{k}_{n}': pub[k][j] for k in pub for j, n in enumerate(('mover', 'still', 'nothing'))}, fov=b.fov))
        for m in F[F.matched == 1].itertuples(): last[m.id] = m
    pr = load_obstacles(f'{D}/{w}/bag', topic='/b/obstacles')[0]; z = C.odom_ground_z(c.odom); pt = np.unique(pr.t_ns)
    def sc(p):
        y, gate, _ = C.joint_ignore(p, ign, fr, od, z, c); s = evaluate(gt, y, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate)).to_dict(); return s['fp'], s['fn'], s['idsw'], s['num_gt']
    Z = {'b': sc(pr)}
    for a, X in add.items():
        p = pr.copy(); N = []
        for x in X.values():
            t = pt[np.argmin(np.abs(pt / 1e9 - x.t))]; m = (p.t_ns == t) & (p.track_id == x.id)
            if m.any(): p.loc[m, 'state'] = 'dynamic'; continue
            n = pr[pr.l.notna()]; n = n.iloc[(n.t_ns - t).abs().argmin()].copy(); n[['t_ns', 'track_id', 'x', 'y', 'l', 'w', 'h', 'yaw', 'state']] = [t, x.id, x.x, x.y, x.sx, x.sy, x.sz, 0., 'dynamic']; N.append(n)
        if N: p = pd.concat([p, pd.DataFrame(N)]).astype(pr.dtypes.to_dict()); p = p[~((p.l.isna()) & p.t_ns.isin([n.t_ns for n in N]))]
        Z[a] = sc(p.sort_values('t_ns', kind='stable').reset_index(drop=True)); Z[a + '_n'] = len(X)
    return K, R, Z
if __name__ == '__main__':
    with Pool(9) as P: r = P.map(one, WS.split(','), chunksize=1)
    pd.set_option('display.width', 250); K = pd.DataFrame(sum((x[0] for x in r), [])); A = pd.DataFrame(sum((x[1] for x in r), [])); A.to_csv(OUT, index=False, float_format='%.3f')
    print('PART 1'); print(K.sort_values('rows', ascending=False).round(2).to_string(index=False)); K['reach'] = np.where(K.lost_ticks == 0, 'donor never lost', np.where(K.dist.isna(), 'no common tick', np.where(K.dist < DIST, 'within 0.6 m', 'further')))
    print(K.groupby(['reach', 'together']).rows.agg(['size', 'sum']).to_string())
    print('\nPART 2: handovers, and the boxes of the heir until it earns the label itself (5 s at most)'); print(A.groupby('together')[['on_mover', 'on_still', 'on_nothing']].sum().assign(handovers=A.groupby('together').size()).to_string())
    print(A[A.together].groupby('w')[['on_mover', 'on_still', 'on_nothing']].sum().to_string())
    print('\nof these, the boxes that would be published dynamic: the inherited history lifts the revealed-background check, speed and size gates still hold (gate); motion evidence of the tick too (strict)')
    N = [f'{k}_{n}' for k in ('gate', 'strict') for n in ('mover', 'still', 'nothing')]; print(A.groupby('together')[N].sum().to_string()); print(A[A.together].groupby('w')[N].sum().to_string()); print('in camera view / out:', A[A.together].groupby('fov')[['on_mover', 'on_still', 'on_nothing']].sum().to_dict('index'))
    print('\nPART 3, e4'); W = WS.split(',')
    for a in ('b', 'gate', 'strict'):
        fp, fn, sw, n = (sum(x[2][a][i] for x in r) for i in range(4)); d = {w: sum(x[2][a][:3]) - sum(x[2]['b'][:3]) for w, x in zip(W, r)}
        print(f'{a:7s} MOTA {100 * (1 - (fp + fn + sw) / n):.2f} FP {fp} FN {fn} IDSW {sw} errors {fp + fn + sw} vs b {sum(d.values()):+d} better {sum(v < 0 for v in d.values())} worse {sum(v > 0 for v in d.values())} boxes {sum(x[2].get(a + "_n", 0) for x in r)}', d)
