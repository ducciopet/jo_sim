#!/usr/bin/env python3
"""Where the false positives of G0 and PS2 come from (22/12), CODa DEV windows only, 5 reps, e4 (--ignore-order joint), 'full' level.
One row per FP and grid frame. kind, first that applies (distances between centres, on that grid frame):
  duplicate  a scored agent already matched to another prediction lies within 1.5 m
  displaced  a scored agent that is unmatched lies within 2.5 m (the FP and the FN are the same agent)
  near_ign   an ignored annotated object lies within 2.5 m (piece of it outside its ignore disc)
  near_other a matched scored agent lies at 1.5-2.5 m
  none       no annotation within 2.5 m
-> eval/results/dev/fp_kinds_22dec/{rows.csv.gz,summary.txt}. Needs the eval packages (container, see rescore_local.sh)."""
import argparse, json, os, sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval')]
import coda_eval as C
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry, load_track_classes
W = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); R = Path('eval/results/dev/pairsplit2_aw'); O = Path('eval/results/dev/fp_kinds_22dec')


def one(job):
    a, w, k = job; t = a if k == 1 else f'{a}r{k}'; d = json.load(open(R / 'e4' / a / 'e3' / f'{t}_{w}.json')); c = argparse.Namespace(**d['config'])
    od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load_obstacles(c.run, c.topic)[0]
    p, gate, _ = C.joint_ignore(pr, ign, fr, od, C.odom_ground_z(c.odom), c)
    cfg = EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False); grid = make_grid(gt, cfg)
    ft = fr / 1e9; by = {x: g[['x', 'y']].to_numpy(float) for x, g in ign.groupby('t_ns')}
    ob = p[p.l.notna()]; info = {(int(s), int(i)): v for s, i, *v in ob[['t_ns', 'track_id', 'l', 'w', 'h', 'vx', 'vy']].itertuples(index=False)}
    first, st = ob.groupby('track_id').t_ns.min() / 1e9, np.unique(p.t_ns.to_numpy())
    cls = {}                                       # last class each track ever published
    for (_, i), v in sorted(load_track_classes(c.run).items()): cls[i] = v
    out = []
    for tt, G, P in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p, grid, cfg)):
        P = gate(tt, G, P); m = _match(G, P, c.match_dist)[0]; mp = {j for _, j, _ in m}; mg = {i for i, _, _ in m}
        ig = by.get(fr[np.argmin(abs(ft - tt))], np.zeros((0, 2))); s = int(st[np.searchsorted(st / 1e9, tt, side='right') - 1]); r = np.array([np.interp(tt, od['t_ns'] / 1e9, od[q]) for q in 'xy']) if hasattr(od, 'columns') else None
        for j, q in enumerate(P):
            if j in mp: continue
            dm = min([np.hypot(g[1] - q[1], g[2] - q[2]) for i, g in enumerate(G) if i in mg], default=99.); du = min([np.hypot(g[1] - q[1], g[2] - q[2]) for i, g in enumerate(G) if i not in mg], default=99.)
            di = np.hypot(ig[:, 0] - q[1], ig[:, 1] - q[2]).min() if len(ig) else 99.
            kind = 'duplicate' if dm <= 1.5 else 'displaced' if du <= 2.5 else 'near_ign' if di <= 2.5 else 'near_other' if dm <= 2.5 else 'none'
            l, ww, h, vx, vy = info.get((s, int(q[0])), [np.nan] * 5)
            out.append((a, w, k, round(tt - grid[0], 1), int(q[0]), round(q[1], 2), round(q[2], 2), q[3], kind, cls.get(int(q[0]), ''), max(l, ww), h, np.hypot(vx, vy), tt - first[int(q[0])], dm, du, di))
    assert len(out) == d['metrics']['full']['fp'], (job, len(out), d['metrics']['full']['fp'])
    return out


if __name__ == '__main__':
    with Pool(10) as pool: rows = [r for x in pool.imap_unordered(one, [(a, w, k) for a in ('G0', 'PS2') for w in W for k in range(1, 6)]) for r in x]
    D = pd.DataFrame(rows, columns='arm w k t id x y state kind cls L h speed age d_matched d_unmatched d_ign'.split()); O.mkdir(parents=True, exist_ok=True); D.to_csv(O / 'rows.csv.gz', index=False, float_format='%.2f')
    pd.set_option('display.width', 200); f = open(O / 'summary.txt', 'w')
    def show(h, x): s = f'\n## {h} (FP per rep)\n{(x / 5).round(1).to_string()}'; print(s); f.write(s + '\n')
    show('kind', D.groupby(['kind', 'arm']).size().unstack(fill_value=0)); show('kind x state', D.groupby(['kind', 'state', 'arm']).size().unstack(fill_value=0))
    show('window', D.groupby(['w', 'arm']).size().unstack(fill_value=0)); show('PS2 window x kind', D[D.arm == 'PS2'].groupby(['w', 'kind']).size().unstack(fill_value=0))
    show('PS2 kind x class', D[D.arm == 'PS2'].groupby(['cls', 'kind']).size().unstack(fill_value=0))
