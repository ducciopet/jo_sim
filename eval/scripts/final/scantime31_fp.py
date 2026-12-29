#!/usr/bin/env python3
"""Which objects are the false 'still but movable' boxes of scantime31 (OW original windows, NW scans at their true instant), e4 full. One row per track: class, how long, size, nearest annotated object (scored or not).
usage (evaluation container): scantime31_fp.py <results dir with e4_<arm>_<w>.json> [arms, default OW,NW]"""
import argparse, json, sys
from multiprocessing import Pool
import numpy as np, pandas as pd
sys.path[:0] = ['eval']
import coda_eval as C
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry, load_track_classes
ARMS = sys.argv[2].split(',') if len(sys.argv) > 2 else ('OW', 'NW')
W = '0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split()
def one(q):
    a, w = q; d = json.load(open(f'{sys.argv[1]}/e4_{a}_{w}.json')); c = argparse.Namespace(**d['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(c.run, c.topic)[0]
    p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c); cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, pred_gate_fn=gate); grid = make_grid(gt, cfg); G, P = sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)
    g0 = pd.read_csv(c.gt); g0 = g0[g0.track_id != -1]; cl = {}
    for (_, i), v in sorted(load_track_classes(c.run).items()): cl.setdefault(i, []).append(v)
    ob = p[p.l.notna()]; sz = ob.groupby('track_id')[['l', 'w', 'h']].median().rename(columns={'w': 'wd'}); R = []
    for t, gs, ps in zip(grid, G, P):
        ps = gate(t, gs, ps); m, _ = _match(gs, ps, cfg.match_dist); used = {x[1] for x in m}; n = g0[np.abs(g0.t_ns / 1e9 - t) < .06]
        for j, x in enumerate(ps):
            if j in used: continue
            i = int(x[0]); r = np.hypot(n.x - x[1], n.y - x[2]) if len(n) else np.array([99.]); R.append(dict(arm=a, w=w, id=i, t=t, x=x[1], y=x[2], state=[v for v in x if isinstance(v, str)][0], cls=pd.Series(cl.get(i, [''])).replace('', np.nan).mode().tolist()[:1], near=float(np.min(r)), what=n['class'].iloc[int(np.argmin(r))] if len(n) else '', **(sz.loc[i].to_dict() if i in sz.index else {})))
    assert len(R) == d['metrics']['full']['fp'], (q, len(R), d['metrics']['full']['fp']); return R
if __name__ == '__main__':
    with Pool(9) as P: A = pd.DataFrame(sum(P.map(one, [(a, w) for w in W for a in ARMS], chunksize=1), []))
    A['cls'] = A.cls.map(lambda v: v[0] if v else '-'); pd.set_option('display.width', 220); print(A.groupby(['arm', 'state']).size().unstack().to_string()); Q = A[A.state == 'potentially_dynamic']
    print(Q.groupby(['cls', 'arm']).size().unstack(fill_value=0).to_string())
    T = Q.groupby(['w', 'arm', 'id']).agg(rows=('t', 'size'), t0=('t', 'min'), t1=('t', 'max'), cls=('cls', 'first'), x=('x', 'median'), y=('y', 'median'), l=('l', 'first'), wd=('wd', 'first'), h=('h', 'first'), near=('near', 'median'), what=('what', lambda s: s.mode().iloc[0])).reset_index(); t0 = A.groupby('w').t.min(); T.t0 -= T.w.map(t0); T.t1 -= T.w.map(t0)
    T = T.sort_values('rows', ascending=False); print(T.groupby('arm').rows.agg(['size', 'sum']).to_string()); print(T.head(34).round(1).to_string(index=False))
