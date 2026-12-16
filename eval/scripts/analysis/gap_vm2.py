#!/usr/bin/env python3
"""What does VM2 (sins c9bc2c7, coda_v5vm) still get wrong? Gap analysis of the VM2 A/B runs (user request 15/12, lab session).
Pure analysis of the run outputs on the NAS (derived/sins_final/dev/vehmem2/coda/{G0,VM}/<w>_r<k>), e3 pipeline as
idsw_diag.py (merged label mode, 1 m Hungarian gate on the 10 Hz grid = harness.metrics.evaluate). For each arm and run:
FN  every unmatched GT row, by class (Pedestrian / rider / vehicle), in/out camera FOV, moving or not, and by the pipeline stage
    where it is lost (as person_misses.py, checked from the output backwards, first that applies):
      6 swallowed    a published box contains the GT centre, or a published object within 1 m is matched to another GT
      5 displaced    a published object within 1-2.5 m (published, beyond the 1 m gate)
      4 static       a /sins/tracker/tracks track with state 'static' within 1 m / box containing the centre
      3 unpublished  a dynamic/PD track on /sins/tracker/tracks within 1 m that is not published this tick
      2 no track     a fused detection (/sins/dbscan_detector/fused/detections3d) within 1 m or containing the centre
      1 no detection nothing within 1 m
FP  every unmatched published row: 'near GT <= 1 m' (a second object on an already matched agent), 'displaced 1-2.5 m',
    'no GT within 2.5 m' (clutter); with box length and range from the robot.
IDSW by kind (idsw_diag.py: swap / replaced / reacquired) and class.
usage: gap_vm2.py [windows...]  -> eval/results/dev/vehmem2/gaps/{gap_fn.csv,gap_fp.csv,gap_idsw.csv,gap_vm2.log}"""
import os, sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
import pandas as pd
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import idsw_diag as D   # noqa: E402
import coda_eval as CE   # noqa: E402
import person_misses as PM   # noqa: E402
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match   # noqa: E402
from harness.tracks import objects   # noqa: E402
D.N = Path(D.NR) / os.environ.get('GAPN', 'derived/sins_final/dev/vehmem2/coda')
OUT = Path('eval/results/dev/vehmem2/gaps')
ARMS = os.environ.get('GAPARMS', 'G0 VM').split(); REPS = tuple(int(x) for x in os.environ.get('REPS', '1 2 3').split())
OUT = Path(os.environ.get('GAPOUT', str(OUT)))
WS = sys.argv[1:] or ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']
CAUSES = {1: 'no detection', 2: 'detected, no track', 3: 'track not published', 4: 'published as static', 5: 'displaced 1-2.5 m', 6: 'swallowed / merged'}


def ccls(c):
    return 'Pedestrian' if c == 'Pedestrian' else ('rider' if c in D.RIDE else 'vehicle')


def one(job):
    a, w, k = job
    run = D.N / a / f'{w}_r{k}' / f'{D.tag(a, k)}_v2_{D.win(w)}'
    A = D.args_e3(w, run)
    odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, fr, odom, CE.odom_ground_z(A.odom), A)
    raw = pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    fovt = {i: (g['t_ns'].to_numpy() / 1e9, (g['in_fov'].astype(str) == 'True').to_numpy()) for i, g in raw.sort_values('t_ns').groupby('track_id')}
    cfg = EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(pred, grid, cfg)
    po = objects(pred)
    pbox = {(int(t), int(i)): (x, y, l, ww, yw) for t, i, x, y, l, ww, yw in zip(po['t_ns'], po['track_id'], po['x'], po['y'], po['l'], po['w'], po['yaw'])}
    pt = np.unique(po['t_ns'].to_numpy()) if len(po) else np.array([], int)
    TT, TB = PM.boxes(run, '/sins/tracker/tracks'); DT, DB = PM.boxes(run, '/sins/dbscan_detector/fused/detections3d')
    rx = lambda t: (np.interp(t, odom[:, 0], odom[:, 1]), np.interp(t, odom[:, 0], odom[:, 2]))
    fn, fp = [], []
    for kk, (tg, gts, ps) in enumerate(zip(grid, G, P)):
        m, _ = _match(gts, ps, 1.0); mg = {i for i, _, _ in m}; mp = {j: i for i, j, _ in m}
        j0 = np.searchsorted(pt / 1e9, tg + 1e-6) - 1; ptk = int(pt[j0]) if j0 >= 0 else None
        r0 = rx(tg)
        for i, (gid, x, y, st) in enumerate(gts):
            if i in mg: continue
            ft, fv = fovt.get(gid, (np.array([tg]), np.array([False])))
            dd = [np.hypot(p[1] - x, p[2] - y) for p in ps]; cause = None
            for j, p in enumerate(ps):
                b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
                if (b and PM.contains(b, x, y)) or (dd[j] <= 1.0 and j in mp and mp[j] != i):
                    cause = 6; break
            if cause is None and any(1.0 < q <= 2.5 for q in dd): cause = 5
            if cause is None:
                tr = [b for b in PM.at(TT, TB, tg) if np.hypot(b[0] - x, b[1] - y) <= 1.0 or PM.contains(b, x, y)]
                if any(b[5] == 'static' for b in tr): cause = 4
                elif tr: cause = 3
            if cause is None:
                de = [b for b in PM.at(DT, DB, tg) if np.hypot(b[0] - x, b[1] - y) <= 1.0 or PM.contains(b, x, y)]
                cause = 2 if de else 1
            fn.append(dict(arm=a, w=w, k=k, t=round(tg - grid[0], 1), gid=gid, cls=ccls(cls.get(gid, '?')), moving=st == 'dynamic',
                           fov=bool(fv[int(np.argmin(np.abs(ft - tg)))]), rng=round(float(np.hypot(x - r0[0], y - r0[1])), 1), cause=CAUSES[cause]))
        for j, p in enumerate(ps):
            if j in mp: continue
            dg = min((np.hypot(p[1] - x, p[2] - y) for _, x, y, _ in gts), default=np.inf)
            b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
            kind = 'near GT <= 1 m' if dg <= 1.0 else ('displaced 1-2.5 m' if dg <= 2.5 else 'no GT within 2.5 m')
            fp.append(dict(arm=a, w=w, k=k, t=round(tg - grid[0], 1), pid=int(p[0]), kind=kind, state=p[3],
                           len=None if b is None else round(max(b[2], b[3]), 1), rng=round(float(np.hypot(p[1] - r0[0], p[2] - r0[1])), 1)))
    return fn, fp


if __name__ == '__main__':
    jobs = [(a, w, k) for w in WS for a in ARMS for k in REPS if (D.N / a / f'{w}_r{k}').is_dir()]
    nrep = {a: len({k for aa, _, k in jobs if aa == a}) for a in ARMS}
    with ProcessPoolExecutor(4) as ex:
        res = list(ex.map(one, jobs))
    D.ARMS = ARMS
    with ProcessPoolExecutor(4) as ex:
        ires = list(ex.map(D.one, jobs))
    fn = pd.DataFrame([x for f, _ in res for x in f]); fp = pd.DataFrame([x for _, f in res for x in f])
    ev = pd.DataFrame([e for _, es in ires for e in es])
    OUT.mkdir(parents=True, exist_ok=True)
    fn.to_csv(OUT / 'gap_fn.csv', index=False); fp.to_csv(OUT / 'gap_fp.csv', index=False); ev.to_csv(OUT / 'gap_idsw.csv', index=False)
    L = []; p = lambda s: (L.append(s), print(s))
    def mean(df, keys):
        c = df.groupby(keys).size(); a = c.index.get_level_values('arm') if 'arm' in keys else None
        return (c / (pd.Series(a, index=c.index).map(nrep) if a is not None else nrep[ARMS[-1]])).round(1)
    p('# VM2 gaps (e3, merged, 1 m; all counts are the mean per rep, summed over the 9 dev windows)')
    p('\n## totals per arm'); nr = pd.Series(nrep); p(f'reps per arm: {nrep}'); p(pd.DataFrame({'FN': fn.groupby('arm').size() / nr, 'FP': fp.groupby('arm').size() / nr,
                                             'IDSW': ev.groupby('arm').size() / nr}).round(1).to_string())
    p('\n## FN by cause'); p(mean(fn, ['cause', 'arm']).unstack().fillna(0).to_string())
    p('\n## FN by class x FOV x moving'); p(mean(fn, ['cls', 'fov', 'moving', 'arm']).unstack().fillna(0).to_string())
    p('\n## VM FN by class x cause'); p(mean(fn[fn.arm == ARMS[-1]], ['cls', 'cause']).unstack().fillna(0).to_string())
    p('\n## VM FN by FOV x cause'); p(mean(fn[fn.arm == ARMS[-1]], ['fov', 'cause']).unstack().fillna(0).to_string())
    p('\n## FN by range bin'); fn['rbin'] = pd.cut(fn.rng, [0, 5, 10, 15, 20, 99]); p(mean(fn, ['rbin', 'arm']).unstack().fillna(0).to_string())
    p('\n## FN per window'); p(mean(fn, ['w', 'arm']).unstack().fillna(0).to_string())
    p('\n## FP by kind'); p(mean(fp, ['kind', 'arm']).unstack().fillna(0).to_string())
    p('\n## FP by state'); p(mean(fp, ['state', 'arm']).unstack().fillna(0).to_string())
    fp['lbin'] = pd.cut(fp.len.fillna(0), [-1, 1, 3, 6, 99], labels=['<1 m', '1-3 m', '3-6 m', '>6 m'])
    p('\n## VM FP by kind x box length'); p(mean(fp[fp.arm == ARMS[-1]], ['kind', 'lbin']).unstack().fillna(0).to_string())
    p('\n## FP per window'); p(mean(fp, ['w', 'arm']).unstack().fillna(0).to_string())
    p('\n## IDSW by kind x class'); p(mean(ev, ['kind', 'cls', 'arm']).unstack().fillna(0).to_string())
    p('\n## IDSW per window'); p(mean(ev, ['w', 'arm']).unstack().fillna(0).to_string())
    (OUT / 'gap_vm2.log').write_text('\n'.join(L) + '\n')
