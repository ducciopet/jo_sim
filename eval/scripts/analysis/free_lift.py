#!/usr/bin/env python3
""""That place was seen empty" against the two label blocks that cost most (24/12): disocclusion (background revealed behind a mover) and the size gate. Tracker-only replays with
the tracker's log. For every tick on which only one of the two blocks an unclassified track that passed all the motion tests, the share of the box's points whose direction, in the scan
taken when the box was one length back (0.5-3 s), had its nearest return beyond the point (free), as in free_before.py. Revealed background was hidden, not free.
Then e4 of the rule: free >= 0.5 -> the row is published dynamic. An estimate: it acts after the fact, tick by tick; 'wait' arms: only after the tracker's own confirm ticks (5 out of view, 8 in view) in a row with free >= 0.5.
usage (evaluation container): free_lift.py <PS2 json dir> <replays dir> <window,...> <out csv.gz>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, WS, OUT = sys.argv[1:5]; sys.argv = ['x', '-', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis'), str(J / 'eval/diagnostics/free_space')]
import numpy as np, pandas as pd
import coda_eval as C
from collections import defaultdict
from multiprocessing import Pool
from free_before import A7, image
from first_vote import Ann
from free_space_probe import read_odom, scans
from vehicle_box_live2 import read
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_obstacles, load_odometry, stamp_ns, yaw_from_quat
from harness.tracks import EMPTY_FRAME_ID, make_tracks
def one(w):
    c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); z = C.odom_ground_z(c.odom); an = Ann(c); T, M = read_odom(c.odom)
    L = pd.read_csv(f'{D}/{w}/dbg.csv', on_bad_lines='skip', low_memory=False); L = L[(L.status == 'static') & (L.matched == 1) & (L.speed_ok == 1) & (L.motion_ev == 1) & ((L.disocc == 1) | ((L.size_ok == 0) & (L.dyn_ticks >= L.confirm_ticks)))]; K = {(round(a, 3), int(i)): ('disocclusion' if d else 'size gate', int(k)) for a, i, d, k in zip(L.t, L.id, L.disocc, L.confirm_ticks)}
    B = []
    for m in read(f'{D}/{w}/bag', '/sins/tracker/tracks'):
        t = stamp_ns(m.header)
        for b in m.detections:
            i = int(b.id.split('_')[-1]); q = K.get((round(t / 1e9, 3), i)); p, s, v = b.bbox.center.position, b.bbox.size, b.results[0].pose.pose.position
            if q and len(b.results) == 1: B.append(dict(t_ns=t, track_id=i, x=p.x, y=p.y, z=p.z, l=s.x, w=s.y, h=s.z, yaw=yaw_from_quat(b.bbox.center.orientation), vx=v.x, vy=v.y, v=float(b.results[0].hypothesis.score), block=q[0], conf=q[1]))
    B = pd.DataFrame(B); B['rng'] = C.robot_dist(B, od); B = B[(B.rng <= 20) & (B.rng >= 1.2)].reset_index(drop=True); by = {a: b for a, b in B.groupby('t_ns')}; tk = np.array(sorted(by)); X = np.array(json.load(open(c.gt[:-4] + '.json'))['T_base_velodyne']); H = []; F = {}
    for ts, q in scans(c.gt[:-7]):
        q = q[np.isfinite(q).all(1)]; q = q[np.linalg.norm(q, axis=1) > .8]; P = M[int(np.argmin(np.abs(T - ts)))] @ X; H.append([ts, q, P, None]); H = H[-32:]
        if not len(tk) or np.abs(tk - ts).min() > 2e6: continue
        near = q[np.hypot(q[:, 0], q[:, 1]) < 26]; G = near @ P[:3, :3].T + P[:3, 3]
        for r in by[int(tk[np.argmin(np.abs(tk - ts))])].itertuples():
            cs, sn = np.cos(r.yaw), np.sin(r.yaw); dx, dy = G[:, 0] - r.x, G[:, 1] - r.y; u = G[(np.abs(cs * dx + sn * dy) <= r.l / 2 + .05) & (np.abs(-sn * dx + cs * dy) <= r.w / 2 + .05) & (np.abs(G[:, 2] - r.z) <= r.h / 2)]
            if len(u) < 5: continue
            lag = np.clip(max(r.l, r.w) / r.v, .5, 3.); h = min(H, key=lambda h: abs((ts - h[0]) / 1e9 - lag))
            if abs((ts - h[0]) / 1e9 - lag) > .15: continue
            if h[3] is None: h[3] = image(h[1])
            p = (u - h[2][:3, 3]) @ h[2][:3, :3]; rr = np.linalg.norm(p, axis=1); I = h[3][((np.arctan2(p[:, 1], p[:, 0]) + np.pi) / A7).astype(int), ((np.arcsin(p[:, 2] / rr) + np.pi / 2) / A7).astype(int)]; m = np.maximum(.3, .02 * rr); F[r.Index] = (len(u), (np.isfinite(I) & (I > rr + m)).mean(), (np.abs(I - rr) <= m).mean(), (I < rr - m).mean(), np.isinf(I).mean())
    B = B.join(pd.DataFrame.from_dict(F, orient='index', columns=['n', 'free', 'occ', 'hidden', 'unknown'])); m = [an.near(*r) for r in B[['t_ns', 'x', 'y']].itertuples(index=False)]; B['d'] = [np.nan if i is None else i[0] for i in m]; B['obj'] = [-1 if i is None or i[2] is None else int(i[2]) for i in m]; g = pd.read_csv(c.gt, keep_default_na=False); V = {int(i): v.sort_values('t_ns')[['t_ns', 'x', 'y']].astype(float).to_numpy() for i, v in g[g['class'] != ''].groupby('track_id')}
    def sp(a):
        if a.obj not in V: return np.nan
        q = V[a.obj]; f = lambda s, j: np.interp(a.t_ns + s * 5e8, q[:, 0], q[:, j]); return np.hypot(f(1, 1) - f(-1, 1), f(1, 2) - f(-1, 2))
    B['gtv'] = [sp(a) for a in B.itertuples()]; run = {}; W = []
    for a in B.sort_values('t_ns').itertuples():   # the tracker's own wait: confirm_ticks scans in a row, each with the place seen empty
        t0, n = run.get(a.track_id, (0, 0)); n = (n + 1 if a.t_ns - t0 < 1.6e8 else 1) if a.free >= .5 else 0; run[a.track_id] = (a.t_ns, n); W.append((a.Index, n))
    B['streak'] = pd.Series(dict(W)); K5 = B.streak >= B.conf; gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(f'{D}/{w}/bag')[0]; o = pr[pr.l.notna()].to_dict('records'); R = dict(w=w)
    for n, s in (('off', B[:0]), ('disocc', B[(B.free >= .5) & (B.block == 'disocclusion')]), ('size', B[(B.free >= .5) & (B.block == 'size gate')]), ('both', B[B.free >= .5]), ('both, wait', B[K5]), ('disocc, wait', B[K5 & (B.block == 'disocclusion')]), ('size, wait', B[K5 & (B.block == 'size gate')]), ('both, no evidence', B)):
        x = o + [dict(o[0], **{k: r[k] for k in ('t_ns', 'track_id', 'x', 'y', 'z', 'l', 'w', 'h', 'yaw', 'vx', 'vy')}, state='dynamic') for r in s.to_dict('records')]; have = {int(q['t_ns']) for q in x}; y = make_tracks(x + [dict(t_ns=int(t), track_id=EMPTY_FRAME_ID) for t in pr.t_ns.unique() if int(t) not in have]); y, gate, _ = C.joint_ignore(y, ign, fr, od, z, c); S = evaluate(gt, y, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate)).to_dict(); R[n] = (S['fp'], S['fn'], S['idsw'], S['num_gt'])
    return B.assign(win=w), R
if __name__ == '__main__':
    pd.set_option('display.width', 200)
    with Pool(6) as P: r = P.map(one, WS.split(','), chunksize=1)
    A = pd.concat([x[0] for x in r], ignore_index=True); A.to_csv(OUT, index=False, float_format='%.3f'); A = A[A.d.notna()]; A['truth'] = np.where(A.d > 1, 'false', np.where(A.d > .5, 'edge', np.where(A.gtv > .3, 'mover', 'still agent'))); print('blocked rows', A.groupby(['block', 'truth']).size().unstack(fill_value=0).to_string()); print('without answer', round(A.free.isna().mean(), 3)); V = A[A.free.notna()]
    print('\nmedians'); print(V.groupby(['block', 'truth'])[['n', 'free', 'occ', 'hidden', 'unknown']].median().round(2).to_string()); print('\nrows by free share'); print(V.groupby(['block', pd.cut(V.free, [-1, .1, .25, .5, .75, .9, 1]), 'truth'], observed=False).size().unstack().to_string())
    S = [x[1] for x in r]; print('\ne4 on the replays')
    for n in ('off', 'disocc', 'size', 'both', 'disocc, wait', 'size, wait', 'both, wait', 'both, no evidence'):
        fp, fn, sw, N = (sum(s[n][i] for s in S) for i in range(4)); d = [sum(s[n][:3]) - sum(s['off'][:3]) for s in S]; print(f"{n:18s} MOTA {100 * (1 - (fp + fn + sw) / N):.2f} FP {fp} FN {fn} IDSW {sw}  windows better {sum(q < 0 for q in d)} worse {sum(q > 0 for q in d)}", dict(zip([s['w'] for s in S], d)))
