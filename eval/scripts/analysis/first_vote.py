#!/usr/bin/env python3
"""Class at the first vote instead of the second (23/12), from tracker replays on recorded runs, no complete runs. B2 = as today (2 votes), T1 = 1 vote.
VOTE lines come from a trial copy of tracker_node (9eab8e9) that logs every vote on a track without a class, with the YOLO confidence behind it.
usage (evaluation container): first_vote.py <replays dir with B2/ T1/ [others]> [arms, default B2,T1]"""
import argparse, glob, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); D = sys.argv[1] if len(sys.argv) > 1 else ''; ARMS = (sys.argv[2] if len(sys.argv) > 2 else 'B2,T1').split(','); sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np, pandas as pd
import coda_eval as C
from math import comb
from multiprocessing import Pool
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_obstacles, load_odometry
GRP = {'person': 'person', 'bicycle': 'bike', 'motorbike': 'bike', 'motorcycle': 'bike', 'car': 'vehicle', 'truck': 'vehicle', 'bus': 'vehicle', 'Pedestrian': 'person', 'Bike': 'bike', 'Scooter': 'bike', 'horse': 'horse', 'Horse': 'horse'}
W = ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']
cols = 'stamp id hits cls strong conf pend after mask x y z sx sy sz'.split()
class Ann:
    def __init__(s, c):
        g = pd.read_csv(c.gt, keep_default_na=False); s.fr = np.unique(g.t_ns); g = g[g.track_id.astype(str) != str(C.EMPTY_FRAME_ID)]
        s.by = {t: (q[['x', 'y', 'yaw', 'l', 'w']].astype(float).to_numpy(), [GRP.get(k, 'vehicle') for k in q['class']], q.track_id.to_numpy(), q.in_fov.astype(str).to_numpy() == 'True') for t, q in g.groupby('t_ns')}
    def near(s, t, x, y):   # (distance from the closest annotated footprint, its class group, id, in camera), None if no annotated scan within 0.1 s
        k = np.argmin(np.abs(s.fr - t))
        if abs(s.fr[k] - t) > 1.0e8: return None
        if s.fr[k] not in s.by: return 99., '', None, False
        a, g, i, f = s.by[s.fr[k]]; dx, dy = x - a[:, 0], y - a[:, 1]; c, n = np.cos(a[:, 2]), np.sin(a[:, 2]); d = np.hypot(np.maximum(np.abs(c * dx + n * dy) - a[:, 3] / 2, 0), np.maximum(np.abs(-n * dx + c * dy) - a[:, 4] / 2, 0)); j = int(np.argmin(d)); return d[j], g[j], i[j], f[j]
def one(q):
    w, k = q; c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); an = Ann(c); S = []; V = []; F = {}
    for a in ARMS:
        p = load_obstacles(f'{D}/{a}/{w}_r{k}')[0]; q_, g, _ = C.joint_ignore(p, ign, fr, od, z, c); M = evaluate(gt, q_, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g)).to_dict()
        o = C.objects(p); o = o[(C.robot_dist(o, od) <= 20) & (C.robot_dist(o, od) >= 1.2) & (o.z - np.interp(o.t_ns / 1e9, z[:, 0], z[:, 1]) <= 2.5)]; n = [an.near(*r) for r in o[['t_ns', 'x', 'y']].itertuples(index=False)]; ok = np.array([m is not None for m in n], bool); far = np.array([m is not None and m[0] > 1.0 for m in n], bool); pd_ = (o.state == 'potentially_dynamic').to_numpy()
        S.append(dict(arm=a, w=w, k=k, fp=M['fp'], fn=M['fn'], idsw=M['idsw'], num_gt=M['num_gt'], err=M['fp'] + M['fn'] + M['idsw'], pd_nothing=int((far & pd_).sum()), pd_rows=int((ok & pd_).sum()), scans=p.t_ns.nunique()))
        f = {}
        for t, m in zip(o.t_ns, n):
            if m is not None and m[0] <= 0.5: f.setdefault(m[2], t)
        F[a] = f
        v = pd.read_csv(pd.io.common.StringIO('\n'.join(x[5:] for x in open(f'{D}/{a}/{w}_r{k}.log', errors='replace') if x.startswith('VOTE,'))), names=cols)
        if a != 'B2' or v.empty: continue
        rb = od.t if hasattr(od, 't') else None; vv = v.assign(t_ns=(v.stamp * 1e9).round().astype('int64'), track_id=v.id); vv['rd'] = C.robot_dist(vv, od)
        for i, h in vv.groupby('id'):
            h = h.sort_values('stamp'); r = h.iloc[0]
            if r.hits >= 10: V.append(dict(w=w, k=k, old=True)); continue
            m = an.near(r.t_ns, r.x, r.y); got = h[h.after != '-']; nxt = h[(h.stamp > r.stamp + 1e-6) & (h.cls == r.cls)]
            V.append(dict(w=w, k=k, old=False, cls=r.cls, strong=int(r.strong), conf=r.conf, hits=int(r.hits), rd=r.rd, d=np.nan if m is None else m[0], g='' if m is None else m[1], right=m is not None and m[0] <= 0.5 and GRP.get(r.cls) == m[1], wrongcls=m is not None and m[0] <= 0.5 and GRP.get(r.cls) != m[1], nothing=m is not None and m[0] > 1.0, scored=m is not None and r.rd <= 20, second=len(nxt) > 0, wait=(got.stamp.iloc[0] - r.stamp) if len(got) else np.nan))
    E = [dict(w=w, k=k, obj=i, arm=a, gain=(F['B2'][i] - F[a][i]) / 1e9 if i in F['B2'] and i in F[a] else np.nan, only=(i in F[a]) - (i in F['B2'])) for a in ARMS if a != 'B2' for i in set(F['B2']) | set(F[a])]
    return S, V, E
if __name__ == '__main__':
    pd.set_option('display.width', 220)
    with Pool(12) as P: R = P.map(one, [(w, k) for w in W for k in (1, 2, 3)], chunksize=1)
    S, V, E = (pd.DataFrame(sum((r[i] for r in R), [])) for i in range(3)); T = S.groupby('arm')[['fp', 'fn', 'idsw', 'num_gt', 'err', 'pd_nothing', 'pd_rows', 'scans']].sum(); T['mota'] = 100 * (1 - T.err / T.num_gt); print(T.round(2).to_string())
    for a in ARMS[1:]:
        x = S.pivot_table(index=['w', 'k'], columns='arm', values='err'); y = x[a] - x[ARMS[0]]; n = len(y); b = int((y < 0).sum()); print(f'\n{a}: better {b} worse {int((y > 0).sum())} equal {int((y == 0).sum())} of {n} (rule 19/27)'); print(y.unstack('k').to_string())
        e = E[E.arm == a]; print(f'annotated agents: seen in both {e.gain.notna().sum()}, earlier {(e.gain > .05).sum()}, later {(e.gain < -.05).sum()}, mean gain {e.gain.mean():.3f} s, median of the earlier ones {e.gain[e.gain > .05].median():.2f} s, only {a} {(e.only > 0).sum()}, only B2 {(e.only < 0).sum()}')
    print('\nFIRST VOTES (B2) tracks', len(V), 'older than 10 hits', int(V.old.sum())); v = V[(~V.old.astype(bool)) & (V.scored == True)].copy(); [v.__setitem__(c, v[c].astype(float)) for c in ('right', 'wrongcls', 'nothing', 'second', 'strong')]
    f = lambda g: pd.Series(dict(n=len(g), right=g.right.mean(), wrongcls=g.wrongcls.mean(), nothing=g.nothing.mean(), second=g.second.mean(), wait_med=g.wait.median(), wait_mean=g.wait.mean(), n_single=int((g.second == 0).sum()), single_nothing=g.nothing[g.second == 0].mean(), repeat_nothing=g.nothing[g.second == 1].mean()))
    print(f(v).round(3).to_string()); v['c'] = pd.cut(v.conf, [-2, 0, .5, .6, .7, .8, .9, 1.01], labels=['?', '<.5', '.5-.6', '.6-.7', '.7-.8', '.8-.9', '>.9'])
    for b in ('strong', 'cls', 'c'): print(v.groupby(b, observed=True)[['right', 'wrongcls', 'nothing', 'second', 'wait', 'conf']].agg('mean').round(3).assign(n=v.groupby(b, observed=True).size()).to_string())
