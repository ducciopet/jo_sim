#!/usr/bin/env python3
"""Are the false dynamic boxes that track_free_before_share ADDS real movers nobody annotated? (30/12) Recorded runs of 24/12 (free15_aw, BH without the rule, FB with it), e4, annotated scans only.
A false dynamic box = not matched, no annotated agent within 2.5 m. The rule itself asks "was the place empty BEFORE", so before proves nothing here: the judge is AFTER (scans 1, 2, 3 s later: the place is seen empty again), which SINS never sees.
A thing that stood still, or a piece of background revealed behind a mover, is still there afterwards. Controls, same scans: annotated movers, annotated still agents. Hidden rays say nothing; no answer with less than 30% of the points told.
REPLAY=<dir>:<base arm>:<arm> : the same on tracker replays (<dir>/<window>/bag, /<arm>/obstacles) of the windows with corrected instants (inputs30_root).
usage (evaluation container): free_rule_false_real.py <out csv.gz> [reps, default 1]"""
import argparse, json, os, sys; from pathlib import Path; J = Path(__file__).resolve().parents[3]; os.chdir(J); OUT = sys.argv[1]; REPS = [int(x) for x in (sys.argv[2] if len(sys.argv) > 2 else '1').split(',')]; sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd, coda_eval as C, rosbag2_py as rb; from multiprocessing import Pool; from scipy.spatial.transform import Rotation as Ro
from harness.metrics import EvalConfig, _match, sample_gt, sample_pred; from harness.ros_io import load_obstacles, load_odometry; from rclpy.serialization import deserialize_message as de; from sensor_msgs.msg import PointCloud2; from nav_msgs.msg import Odometry; from sensor_msgs_py import point_cloud2 as pc
D = '/home/duccio/datasets_SINS/derived'; DEV = '0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); UN = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(); AZ, EL = np.radians(.5), np.radians(1.)
RP = os.environ.get('REPLAY'); RP = RP and RP.split(':'); A0, A1 = RP[1:] if RP else ('BH', 'FB'); CW = f'{D}/inputs30_root/derived/coda_windows' if RP else f'{D}/coda_windows'
if RP: DEV, UN = ([w.replace('_w', '_t') for w in q] for q in (DEV, UN)); REPS = [1]
BASE = json.load(open('eval/results/dev/smallbox36_aw/e4_SB_3_w2.json'))['config']; DL = 0 if RP else 80_000_000     # the scans show the scene ~80 ms before the original stamp: pose of that instant
def rd(b, k, T):
    R = rb.SequentialReader(); R.open(rb.StorageOptions(uri=b, storage_id='mcap'), rb.ConverterOptions('', '')); R.set_filter(rb.StorageFilter(topics=[k]))
    while R.has_next(): yield de(R.read_next()[1], T)
ns = lambda h: h.stamp.sec * 10**9 + h.stamp.nanosec
def scans(w):
    G = np.array(json.load(open(f'{CW}/coda{w}_gt.json'))['T_base_velodyne']); O = [(ns(m.header), m.pose.pose) for m in rd(f'{CW}/coda{w}_odom', '/odometry/filtered', Odometry)]; ot = np.array([o[0] for o in O]); P = np.array([[o[1].position.x, o[1].position.y, o[1].position.z] for o in O]); Q = np.array([[o[1].orientation.x, o[1].orientation.y, o[1].orientation.z, o[1].orientation.w] for o in O])
    for i in range(1, len(Q)): Q[i] *= 1 if Q[i] @ Q[i-1] >= 0 else -1
    t, S = [], []
    for m in rd(f'{CW}/coda{w}', '/velodyne_points', PointCloud2):
        s = ns(m.header); e = (ot - (s - DL)) / 1e9; q = np.array([np.interp(0, e, Q[:, j]) for j in range(4)]); T = np.eye(4); T[:3, :3] = Ro.from_quat(q / np.linalg.norm(q)).as_matrix(); T[:3, 3] = [np.interp(0, e, P[:, j]) for j in range(3)]; T = T @ G
        x = pc.read_points(m, field_names=('x', 'y', 'z')); X = np.column_stack([x['x'], x['y'], x['z']]).astype(np.float32); X = X[np.isfinite(X).all(1)]; n = np.linalg.norm(X, axis=1); X, n = X[n > 1], n[n > 1]; I = np.zeros((720, 90), np.float32); a = ((np.arctan2(X[:, 1], X[:, 0]) + np.pi) / AZ).astype(int) % 720; h = np.clip(((np.arcsin(X[:, 2] / n) + np.pi / 4) / EL).astype(int), 0, 89); o = np.argsort(-n); I[a[o], h[o]] = n[o]
        t.append(s); S.append((X @ T[:3, :3].T.astype(np.float32) + T[:3, 3].astype(np.float32), np.linalg.inv(T), I))
    return np.array(t), S
def ask(t, S, s, x, y, L):
    k = int(np.argmin(abs(t - s))); X = S[k][0]; Q = X[np.hypot(X[:, 0] - x, X[:, 1] - y) < max(.3, .45 * L)]
    if len(Q) < 5: return np.nan, np.nan
    Q = Q[Q[:, 2] > np.percentile(Q[:, 2], 2) + .25]
    if len(Q) < 5: return np.nan, np.nan
    r = {-1: [], 1: []}
    for dt in (-3, -2, -1, 1, 2, 3):
        i = int(np.argmin(abs(t - s - dt * 1e9)))
        if abs(t[i] - s - dt * 1e9) > 2e8: continue
        Y = Q @ S[i][1][:3, :3].T + S[i][1][:3, 3]; n = np.linalg.norm(Y, axis=1); v = S[i][2][((np.arctan2(Y[:, 1], Y[:, 0]) + np.pi) / AZ).astype(int) % 720, np.clip(((np.arcsin(Y[:, 2] / n) + np.pi / 4) / EL).astype(int), 0, 89)]; g = np.where(v > 0, v, np.nan); f, o = (g > n + .5).sum(), (abs(g - n) <= .5).sum()
        if f + o >= max(4, .3 * len(Q)): r[int(np.sign(dt))].append(f / (f + o))
    return tuple(max(r[q]) if r[q] else np.nan for q in (-1, 1))
def one(w):
    t, S = scans(w); c = argparse.Namespace(**BASE); c.gt = f'{CW}/coda{w}_gt.csv'; c.odom = f'{CW}/coda{w}_odom'; od = load_odometry(c.odom); z = C.odom_ground_z(c.odom); out = []; tot = []; k = w.removeprefix('0_')
    raw = pd.read_csv(c.gt, keep_default_na=False); raw = raw[raw['class'] != ''].astype(dict(x=float, y=float, l=float, w=float, npts=float)); at = {s: g[['x', 'y']].to_numpy() for s, g in raw.groupby('t_ns')}
    for rep in REPS:
        F = {}
        for a in (A0, A1):
            d = f'{RP[0]}/{w}' if RP else f'{D}/sins_final/dev/free15_aw/coda/{a}/{k}_r{rep}'; b = [x for x in Path(d).iterdir() if x.is_dir() and not x.name.endswith('_logs')]; assert len(b) == 1, d
            gt, ign, fr, _ = C.build_gt(c.gt, od, c); o = load_obstacles(str(b[0]), topic=f'/{a}/obstacles' if RP else None)[0]; p, gate, _ = C.joint_ignore(o, ign, fr, od, z, c); cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=gate); grid = np.unique(gt.t_ns.to_numpy()); F[a] = []; fp = fn = 0; sz = {(int(i), int(j)): max(l, q) for i, j, l, q in zip(o.t_ns, o.track_id, o.l.fillna(0), o.w.fillna(0))}; ot = np.unique(o.t_ns.to_numpy())
            for s, G, P0 in zip(grid, sample_gt(gt, grid / 1e9 + 5e-7, cfg), sample_pred(p, grid / 1e9 + 5e-7, cfg)):
                P = gate(s / 1e9 + 5e-7, G, P0); M = _match(G, P, c.match_dist)[0]; ok = {j for _, j, _ in M}; fp += len(P) - len(M); fn += len(G) - len(M); st = int(ot[np.searchsorted(ot, s + 1000) - 1])
                for j, q in enumerate(P):
                    if j in ok or q[3] != 'dynamic': continue
                    A = at.get(s); F[a].append((s, q[0], q[1], q[2], sz.get((st, int(q[0])), .5), np.hypot(A[:, 0] - q[1], A[:, 1] - q[2]).min() if A is not None else np.inf))
            tot.append((w, a, rep, fp, fn))
        for a, b in ((A1, A0), (A0, A1)):
            B = {}
            for q in F[b]: B.setdefault(q[0], []).append(q[2:4])
            for q in F[a]:
                new = not any(np.hypot(u - q[2], v - q[3]) < .75 for u, v in B.get(q[0], [])); out.append((w, rep, a, 'only ' + a if new else 'both', int(q[1]), q[0], q[2], q[3], q[4], q[5], *(ask(t, S, *(q[0], q[2], q[3], q[4])) if q[5] > 2.5 else (np.nan, np.nan))))
    for i, h in raw.groupby('track_id'):
        h = h.sort_values('t_ns'); T = h.t_ns.to_numpy(float) / 1e9; xy = h[['x', 'y']].to_numpy()
        for j in range(0, len(h), 11):
            a, b = np.searchsorted(T, T[j] - 1), min(np.searchsorted(T, T[j] + 1), len(T) - 1)
            if h.npts.iloc[j] < 20 or T[b] - T[a] < 1.5: continue
            d = np.hypot(*(xy[b] - xy[a])); q = 'annotated mover' if d / (T[b] - T[a]) > .5 else 'annotated still' if d < .2 else None
            if q: out.append((w, 0, '-', q, i, h.t_ns.iloc[j], *xy[j], max(h.l.iloc[j], h.w.iloc[j]), 0., *ask(t, S, h.t_ns.iloc[j], *xy[j], max(h.l.iloc[j], h.w.iloc[j]))))
    return out, tot
if __name__ == '__main__':
    with Pool(9) as p: R = p.map(one, DEV + UN, chunksize=1)
    X = pd.DataFrame(sum((r[0] for r in R), []), columns='w rep arm kind id t x y L near before after'.split()); X.to_csv(OUT, index=False); X['set'] = np.where(X.w.isin(DEV), 'dev', 'unseen'); T = pd.DataFrame(sum((r[1] for r in R), []), columns='w arm rep fp fn'.split()); T['set'] = np.where(T.w.isin(DEV), 'dev', 'unseen')
    print(T.groupby(['set', 'arm'])[['fp', 'fn']].sum().to_string()); X['far'] = X.near > 2.5; X['thing'] = X.w + ':' + X.id.astype(str); ctl = X.kind.str.startswith('ann'); Y = X[ctl | X.far]
    v = lambda q: pd.Series(dict(rows=len(q), things=q.thing.nunique(), judged=int(q.after.notna().sum()), left=int((q.after > .6).sum()), still_there=int((q.after < .4).sum())))
    print('false dynamic boxes farther than 2.5 m from any annotated agent, and controls'); print(Y.groupby(['set', 'arm', 'kind']).apply(v, include_groups=False).to_string()); print('only with the rule, by window'); print(Y[Y.kind == 'only ' + A1].groupby(['set', 'w']).apply(v, include_groups=False).to_string()); print('false dynamic boxes within 2.5 m', X[~ctl & ~X.far].groupby(['set', 'arm', 'kind']).size().to_dict())
