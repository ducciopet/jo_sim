#!/usr/bin/env python3
"""Where in the tracker does a 16_w1 rack rider with its OWN fused detection lose its own track? (LOQ 16/12)
Input: the S3dbg diagnostic run (sins f38910f, coda_v6smldbg = coda_v6sml + track_debug_csv), its per-track CSV and
swallow_diag.py's definitions. For every swallowed GT rider row whose fused detection is its own (contains no other GT
centre), at that tick, the tracker's tracks (CSV, every track incl. unconfirmed/suppressed) near the detection centre:
  no track         no track at all whose last observation (ox,oy) or KF position is within 0.35 m of the detection:
                   the detection never spawned/kept a track -> duplicate check (track_duplicate_*), still-memory
                   absorption or extent absorption (all skip spawning)
  taken by other   the detection's position is the last observation of a track whose KF position is the neighbour's
                   (that track is published at the neighbour): association theft
  own, <status>    a track of its own exists; its CSV status (unconfirmed / suppressed / missed / grouped / ...) says why
                   it is not published
usage: swallow_dbg.py <run dir> <tracks.csv>  -> eval/results/dev/stillmem3/swallow/dbg.{csv,log}"""
import sys
from pathlib import Path
import numpy as np
import pandas as pd
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import idsw_diag as D   # noqa: E402
import coda_eval as CE   # noqa: E402
import person_misses as PM   # noqa: E402
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match   # noqa: E402
from harness.tracks import objects   # noqa: E402
W = '16_w1'; R = 0.35
OUT = Path('eval/results/dev/stillmem3/swallow')


def main(run, csv):
    A = D.args_e3(W, Path(run))
    odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, fr, odom, CE.odom_ground_z(A.odom), A)
    raw = pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    cfg = EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(pred, grid, cfg)
    po = objects(pred)
    pbox = {(int(t), int(i)): (x, y, l, w, yw) for t, i, x, y, l, w, yw in zip(po['t_ns'], po['track_id'], po['x'], po['y'], po['l'], po['w'], po['yaw'])}
    pt = np.unique(po['t_ns'].to_numpy())
    DT, DB = PM.boxes(Path(run), '/sins/dbscan_detector/fused/detections3d')
    tc = pd.read_csv(csv); tt = np.unique(tc.t.to_numpy()); byt = {t: g for t, g in tc.groupby('t')}
    rows = []
    for tg, gts, ps in zip(grid, G, P):
        m, _ = _match(gts, ps, 1.0); mg = {i for i, _, _ in m}; mp = {j: i for i, j, _ in m}
        j0 = np.searchsorted(pt / 1e9, tg + 1e-6) - 1; ptk = int(pt[j0]) if j0 >= 0 else None
        dets = PM.at(DT, DB, tg)
        i0 = np.searchsorted(tt, tg + 1e-6) - 1; trk = byt[tt[i0]] if i0 >= 0 and tg - tt[i0] < 0.3 else tc.iloc[:0]
        for i, (gid, x, y, st) in enumerate(gts):
            if i in mg or cls.get(gid) not in D.RIDE: continue
            sw = False
            for j, p in enumerate(ps):
                b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
                if (b and PM.contains(b, x, y)) or (np.hypot(p[1] - x, p[2] - y) <= 1.0 and j in mp and mp[j] != i):
                    sw = True; break
            if not sw: continue
            others = [(x2, y2) for g2, x2, y2, _ in gts if g2 != gid]
            dd = [q for q in dets if PM.contains(q, x, y)] or [q for q in dets if np.hypot(q[0] - x, q[1] - y) <= 1.0]
            if not dd: continue
            q = min(dd, key=lambda q: np.hypot(q[0] - x, q[1] - y))
            if any(PM.contains(q, x2, y2) for x2, y2 in others): continue   # shared detection: not this question
            dob = np.hypot(trk.ox - q[0], trk.oy - q[1]); dkf = np.hypot(trk.x - q[0], trk.y - q[1])
            near = trk[(dob <= R) | (dkf <= R)]
            if near.empty: kind, status, tid = 'no track', '-', -1
            else:
                r = near.loc[np.hypot(near.ox - q[0], near.oy - q[1]).idxmin()]
                own = np.hypot(r.x - q[0], r.y - q[1]) <= R
                kind = 'own track' if own else 'taken by other'; status = r.status; tid = int(r.id)
            pub = [j for j, p in enumerate(ps) if int(p[0]) == tid]
            if not pub: pubk, pd_ = 'not in e3 output', np.nan
            else:
                j = pub[0]; pd_ = round(float(np.hypot(ps[j][1] - x, ps[j][2] - y)), 2)
                pubk = 'unmatched' if j not in mp else ('matched to neighbour' if mp[j] != i else 'matched to it')
            dgq = round(float(np.hypot(q[0] - x, q[1] - y)), 2)
            rows.append(dict(t=round(tg - grid[0], 1), gid=gid, cls=cls[gid], det_len=round(max(q[2], q[3]), 2), kind=kind, pub=pubk, pub_d=pd_, det_d=dgq,
                             status=status, tid=tid, ntracks_1m=int(((np.hypot(trk.x - q[0], trk.y - q[1])) <= 1.0).sum())))
    df = pd.DataFrame(rows); OUT.mkdir(parents=True, exist_ok=True); df.to_csv(OUT / 'dbg.csv', index=False)
    L = [f'# 16_w1 swallowed riders with their own detection, S3dbg ({run}); rows {len(df)}',
         '\n## by kind x status', df.groupby(['kind', 'status']).size().to_string(),
         '\n## own track: status x e3 fate', df.groupby(['status', 'pub']).size().to_string(),
         '\n## distance published own track -> GT / detection -> GT [m] (median by status)', df.groupby('status')[['pub_d', 'det_d']].median().to_string(),
         '\n## by GT rider x kind', df.groupby(['gid', 'kind']).size().unstack(fill_value=0).to_string(),
         '\n## tracks within 1 m of the detection', df.ntracks_1m.value_counts().sort_index().to_string()]
    (OUT / 'dbg.log').write_text('\n'.join(L) + '\n'); print('\n'.join(L))


if __name__ == '__main__':
    main(*sys.argv[1:3])
