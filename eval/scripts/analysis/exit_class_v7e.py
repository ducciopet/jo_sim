#!/usr/bin/env python3
"""V7e (user 14/12): at the camera-FOV exit of each GT person, does the person's track carry the class 'person'?
For every GT person (CODa dev, 9 windows x 3 reps, B0 vs SLG, e3 matching), at the last in-FOV tick where the person is matched
to a published track T: T classified = /sins/tracker/tracks gave T a class at any tick up to the exit (load_track_classes).
Then: does the person keep a matched track (same T) 2 s after the exit? -> eval/results/dev/scanleaf/exit_class_v7e.md"""
import argparse, sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np, pandas as pd
REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'eval')); sys.path.insert(0, str(REPO / 'eval/scripts/analysis'))
import displaced_diag as D   # noqa
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match   # noqa
from harness.ros_io import load_obstacles, load_odometry, load_track_classes   # noqa


def one(job):
    arm, w, k = job; c = w if '_' in w else f'0_{w}'; t = arm if k == 1 else f'{arm}r{k}'
    run = D.RUN / arm / f'{w}_r{k}' / f'{t}_v2_coda{c}'
    a = argparse.Namespace(**D.BASE); a.gt = str(D.W / f'coda{c}_gt.csv'); a.odom = str(D.W / f'coda{c}_odom'); a.run = str(run)
    a.coda_root = '/mnt/nas-imperatore/datasets_SINS/CODa'
    odom = load_odometry(a.odom); gt, ign, frames, _ = D.CE.build_gt(a.gt, odom, a)
    pred, _, _ = load_obstacles(a.run, None); pred, _, _ = D.CE.filter_pred(pred, ign, frames, odom, D.CE.odom_ground_z(a.odom), a)
    raw = pd.read_csv(a.gt, keep_default_na=False); raw = raw[raw.track_id != -1]; cls = raw.groupby('track_id')['class'].first().to_dict()
    fov = {i: (g.t_ns.to_numpy() / 1e9, (g.in_fov.astype(str) == 'True').to_numpy()) for i, g in raw.sort_values('t_ns').groupby('track_id')}
    tc = load_track_classes(run); first = {}
    for (tn, tid), cl in sorted(tc.items()):
        if cl == 'person' and tid not in first: first[tid] = tn / 1e9
    cfg = EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(pred, grid, cfg)
    last_in = {}; after = {}; C = Counter()
    for tg, gts, preds in zip(grid, G, P):
        m, _ = _match(gts, preds, 1.0)
        for i, j, _ in m:
            gid = gts[i][0]
            if cls.get(gid) != 'Pedestrian': continue
            ft, fv = fov[gid]; inf = bool(fv[int(np.argmin(np.abs(ft - tg)))])
            if inf: last_in[gid] = (tg, preds[j][0]); after.pop(gid, None)
            elif gid in last_in: after.setdefault(gid, []).append((tg, preds[j][0]))
    for gid, (te, T) in last_in.items():
        ft, fv = fov[gid]
        if not (ft > te + 0.5).any() or fv[ft > te].all(): continue   # never leaves the FOV in the window
        classified = T in first and first[T] <= te + 1e-6
        kept = any(abs(tt - te - 2.0) <= 0.3 and Tt == T for tt, Tt in after.get(gid, []))
        C[('cls' if classified else 'nocls', 'kept' if kept else 'lost')] += 1
    return arm, C


def main():
    W = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split()
    with ProcessPoolExecutor(6) as ex: R = list(ex.map(one, [(a, w, k) for a in ('B0', 'SLG') for w in W for k in (1, 2, 3)]))
    L = ['# Person tracks at the camera-FOV exit: classified person? kept (same track) 2 s later? (CODa dev 9 windows x 3 reps)', '',
         '| arm | exits | classified | classified: kept 2 s later | unclassified: kept 2 s later |', '|---|---|---|---|---|']
    for a in ('B0', 'SLG'):
        C = Counter()
        for r in R:
            if r[0] == a: C.update(r[1])
        n = sum(C.values()); nc = C[('cls', 'kept')] + C[('cls', 'lost')]; nu = n - nc
        L.append(f"| {a} | {n} | {nc} ({100 * nc / max(n, 1):.0f}%) | {C[('cls', 'kept')]}/{nc} ({100 * C[('cls', 'kept')] / max(nc, 1):.0f}%) | "
                 f"{C[('nocls', 'kept')]}/{nu} ({100 * C[('nocls', 'kept')] / max(nu, 1):.0f}%) |")
    (REPO / 'eval/results/dev/scanleaf/exit_class_v7e.md').write_text('\n'.join(L) + '\n'); print('\n'.join(L))


if __name__ == '__main__':
    main()
