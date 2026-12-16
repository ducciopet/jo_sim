#!/usr/bin/env python3
"""Who swallows the still riders on 16_w1? (user request 16/12, LOQ session; pure analysis of existing runs, no new runs)
For every GT rider row (Bike / Scooter) that gap_vm2.py calls 'swallowed / merged' (a published box contains the GT centre,
or a published object within 1 m is matched to another GT), on the e3 pipeline (merged labels, 1 m gate, 10 Hz grid):
  how     'inside box' (the GT centre lies in a published box) or 'neighbour within 1 m' (closest published object is
          matched to another GT)
  sw_len  length of the swallowing published box [m];  sw_cls  its published class;  sw_state  its state
  sw_gt   class of the GT the swallower is matched to ('-' = unmatched); sw_d  its distance to the swallowed GT centre
  det     at the fused detection stage (/sins/dbscan_detector/fused/detections3d), the detection that contains the GT centre
          (or the nearest within 1 m): 'own' = it contains no other GT centre, 'shared' = it also contains another GT
          centre (the merge happens before the tracker), 'none' = no detection
  nn      distance to the nearest other GT at that tick [m]
usage: swallow_diag.py  (env ARMS="G0:vehmem2:1 2 3 4 6 S3:stillmem3:1 2 3 4 5", W=16_w1)
-> eval/results/dev/stillmem3/swallow/{swallow.csv,swallow.log}"""
import os, sys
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
W = os.environ.get('W', '16_w1')
SPEC = os.environ.get('ARMS', 'G0:vehmem2:1 2 3 4 6 S3:stillmem3:1 2 3 4 5')
OUT = Path(os.environ.get('OUT', 'eval/results/dev/stillmem3/swallow'))


def parse(spec):
    jobs, cur = [], None
    for tok in spec.split():
        if ':' in tok:
            a, d, k = tok.split(':'); cur = (a, d); jobs.append((a, d, int(k)))
        else:
            jobs.append((cur[0], cur[1], int(tok)))
    return jobs


def one(job):
    a, d, k = job
    run = Path(D.NR) / f'derived/sins_final/dev/{d}/coda' / a / f'{W}_r{k}' / f'{D.tag(a, k)}_v2_{D.win(W)}'
    A = D.args_e3(W, run)
    odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, fr, odom, CE.odom_ground_z(A.odom), A)
    raw = pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    cfg = EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(pred, grid, cfg)
    po = objects(pred)
    pbox = {(int(t), int(i)): (x, y, l, ww, yw, c, s) for t, i, x, y, l, ww, yw, c, s in
            zip(po['t_ns'], po['track_id'], po['x'], po['y'], po['l'], po['w'], po['yaw'], po['class'], po['state'])}
    pt = np.unique(po['t_ns'].to_numpy()) if len(po) else np.array([], int)
    DT, DB = PM.boxes(run, '/sins/dbscan_detector/fused/detections3d')
    rows = []
    for tg, gts, ps in zip(grid, G, P):
        m, _ = _match(gts, ps, 1.0); mg = {i for i, _, _ in m}; mp = {j: i for i, j, _ in m}
        j0 = np.searchsorted(pt / 1e9, tg + 1e-6) - 1; ptk = int(pt[j0]) if j0 >= 0 else None
        dets = PM.at(DT, DB, tg)
        for i, (gid, x, y, st) in enumerate(gts):
            if i in mg or cls.get(gid) not in D.RIDE: continue
            hit = None
            for j, p in enumerate(ps):
                b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
                if b and PM.contains(b, x, y):
                    hit = (j, 'inside box', b); break
                if np.hypot(p[1] - x, p[2] - y) <= 1.0 and j in mp and mp[j] != i:
                    hit = (j, 'neighbour within 1 m', b); break
            if hit is None: continue
            j, how, b = hit
            og = mp.get(j); sw_gt = '-' if og is None else cls.get(gts[og][0], '?')
            sw_d = float(np.hypot(ps[j][1] - x, ps[j][2] - y))
            others = [(g2, x2, y2) for g2, x2, y2, _ in gts if g2 != gid]
            nn = min((np.hypot(x2 - x, y2 - y) for _, x2, y2 in others), default=np.inf)
            dd = [q for q in dets if PM.contains(q, x, y)] or [q for q in dets if np.hypot(q[0] - x, q[1] - y) <= 1.0]
            if not dd: det = 'none'
            else:
                q = min(dd, key=lambda q: np.hypot(q[0] - x, q[1] - y))
                det = 'shared' if any(PM.contains(q, x2, y2) for _, x2, y2 in others) else 'own'
            rows.append(dict(arm=a, k=k, t=round(tg - grid[0], 1), gid=gid, cls=cls[gid], st=st, how=how,
                             sw_len=None if b is None else round(max(b[2], b[3]), 1), sw_cls=None if b is None else b[5],
                             sw_state=ps[j][3], sw_gt=sw_gt, sw_d=round(sw_d, 2), det=det, nn=round(float(nn), 2)))
    return rows


if __name__ == '__main__':
    jobs = parse(SPEC)
    with ProcessPoolExecutor(4) as ex:
        df = pd.DataFrame([r for rs in ex.map(one, jobs) for r in rs])
    OUT.mkdir(parents=True, exist_ok=True); df.to_csv(OUT / 'swallow.csv', index=False)
    nrep = df.groupby('arm').k.nunique()
    L = []; p = lambda s: (L.append(str(s)), print(s))
    per = lambda keys: (df.groupby(['arm', 'k'] + keys).size().unstack(['arm', 'k'], fill_value=0))
    p(f'# swallowed GT riders on {W}, per rep (columns arm,rep); jobs {jobs}')
    for keys in (['how'], ['det'], ['sw_gt'], ['sw_cls'], ['sw_state']):
        p(f'\n## by {keys[0]}'); p(per(keys).to_string())
    df['lbin'] = pd.cut(df.sw_len.fillna(0), [-1, 1, 2, 3, 5, 99], labels=['<1', '1-2', '2-3', '3-5', '>5'])
    p('\n## by swallower box length [m]'); p(per(['lbin']).to_string())
    df['nbin'] = pd.cut(df.nn, [0, 0.5, 1, 1.5, 2, 99])
    p('\n## by distance to nearest other GT [m]'); p(per(['nbin']).to_string())
    p('\n## by GT rider id (mean per rep, top 15)'); p((df.groupby(['gid', 'arm']).size().unstack(fill_value=0) / nrep).round(1)
                                                   .sort_values(df.arm.iloc[0], ascending=False).head(15).to_string())
    (OUT / 'swallow.log').write_text('\n'.join(L) + '\n')
