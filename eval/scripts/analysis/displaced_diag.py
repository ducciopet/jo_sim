#!/usr/bin/env python3
"""V7e follow-up (user 14/12, problem 2): why are more persons 'displaced (1-2.5 m)' with the gated cut (SLG) than B0?
Runs: NAS derived/sins_final/dev/cutgate_dell/coda/{B0,SLG}/<w>_r<k>/ (sins 608c0bf, CODa dev x3). e3 view with the config of the
S2 finals (eval/results/final_v2/coda/e3/S2_w1.json), same matching and cause order as person_misses.py; for every displaced person
row (no swallow, published D/PD centre 1-2.5 m away) the nearest such published box is described:
  big       box long side > 1.2 m (a person box grown by a joined piece / merged neighbour)
  along     |offset projected on the GT velocity| > |lateral| and GT speed > 0.3 m/s (track ahead/behind the person: timing/lag)
  det_off   the nearest fused detection (detector output) is itself 1-2.5 m away, none within 1 m (displaced already in the detector)
  in_fov    GT row in the camera FOV (where leaves act)
-> eval/results/dev/scanleaf/displaced_diag.{json,md}"""
import argparse, json, sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np, pandas as pd
REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'eval')); sys.path.insert(0, str(REPO / 'eval/scripts/analysis'))
import coda_eval as CE   # noqa
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match   # noqa
from harness.ros_io import load_obstacles, load_odometry   # noqa
from harness.tracks import objects   # noqa
from person_misses import boxes, at, contains   # noqa
N = Path('/mnt/nas-imperatore/datasets_SINS/derived'); W = N / 'coda_windows'; RUN = N / 'sins_final/dev/cutgate_dell/coda'
DEV = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split()
BASE = json.load(open(REPO / 'eval/results/final_v2/coda/e3/S2_w1.json'))['config']


def one(job):
    arm, w, k = job
    c = w if '_' in w else f'0_{w}'; t = arm if k == 1 else f'{arm}r{k}'
    run = RUN / arm / f'{w}_r{k}' / f'{t}_v2_coda{c}'
    a = argparse.Namespace(**BASE); a.gt = str(W / f'coda{c}_gt.csv'); a.odom = str(W / f'coda{c}_odom'); a.run = str(run)
    a.coda_root = '/mnt/nas-imperatore/datasets_SINS/CODa'
    odom = load_odometry(a.odom); gt, ign, frames, _ = CE.build_gt(a.gt, odom, a)
    pred, _, _ = load_obstacles(a.run, None); pred, _, _ = CE.filter_pred(pred, ign, frames, odom, CE.odom_ground_z(a.odom), a)
    raw = pd.read_csv(a.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    fov = {i: (g['t_ns'].to_numpy() / 1e9, (g['in_fov'].astype(str) == 'True').to_numpy()) for i, g in raw.sort_values('t_ns').groupby('track_id')}
    cfg = EvalConfig(match_dist=a.match_dist, label_mode='merged', skip_missing_gt=False)
    grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(pred, grid, cfg)
    po = objects(pred); pbox = {(int(tt), int(i)): (x, y, l, ww, yw) for tt, i, x, y, l, ww, yw in
                                zip(po['t_ns'], po['track_id'], po['x'], po['y'], po['l'], po['w'], po['yaw'])}
    pt = np.unique(po['t_ns'].to_numpy()) if len(po) else np.array([], int)
    DT, DB = boxes(run, '/sins/dbscan_detector/fused/detections3d')
    last = {}; C = Counter(); rows = []
    for tg, gts, preds in zip(grid, G, P):
        m, _ = _match(gts, preds, cfg.match_dist); mg = {i for i, _, _ in m}; mp = {j: i for i, j, _ in m}
        j0 = np.searchsorted(pt / 1e9, tg + 1e-6) - 1; ptk = int(pt[j0]) if j0 >= 0 else None
        cur = {}
        for i, (gid, x, y, _) in enumerate(gts):
            cur[gid] = (tg, x, y)
            if cls.get(gid) != 'Pedestrian': continue
            ft, fv = fov[gid]; inf = bool(fv[int(np.argmin(np.abs(ft - tg)))])
            C['rows'] += 1
            if i in mg: continue
            dd = [np.hypot(p[1] - x, p[2] - y) for p in preds]; sw = False
            for j, p in enumerate(preds):
                b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
                if (b and contains(b, x, y)) or (dd[j] <= cfg.match_dist and j in mp and mp[j] != i): sw = True; break
            if sw or not any(1.0 < q <= 2.5 for q in dd): continue
            j = min((j for j in range(len(preds)) if 1.0 < dd[j] <= 2.5), key=lambda j: dd[j]); p = preds[j]
            b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
            big = bool(b) and max(b[2], b[3]) > 1.2
            v = None
            if gid in last and 0 < tg - last[gid][0] <= 0.25: v = ((x - last[gid][1]) / (tg - last[gid][0]), (y - last[gid][2]) / (tg - last[gid][0]))
            along = False
            if v is not None and np.hypot(*v) > 0.3:
                u = np.array(v) / np.hypot(*v); o = np.array([p[1] - x, p[2] - y]); along = abs(o @ u) > abs(u[0] * o[1] - u[1] * o[0])
            de = [np.hypot(q[0] - x, q[1] - y) for q in at(DT, DB, tg)]
            det_off = bool(de) and min(de) > 1.0 and min(de) <= 2.5
            det_none = not de or min(de) > 2.5
            C['displaced'] += 1; C['in_fov' if inf else 'out_fov'] += 1
            C['big'] += big; C['along'] += along; C['det_off'] += det_off; C['det_ok'] += (not det_off and not det_none)
            rows.append(dict(t=tg, gid=int(gid), in_fov=inf, dist=dd[j], big=big, along=along, det_off=det_off, long=max(b[2], b[3]) if b else None))
        last.update(cur)
    return dict(arm=arm, w=w, k=k, counts=dict(C), rows=rows)


def main():
    jobs = [(a, w, k) for a in ('B0', 'SLG') for w in DEV for k in (1, 2, 3)]
    with ProcessPoolExecutor(int(sys.argv[1]) if len(sys.argv) > 1 else 6) as ex: R = list(ex.map(one, jobs))
    out = REPO / 'eval/results/dev/scanleaf/displaced_diag'
    json.dump(R, open(out.with_suffix('.json'), 'w'), default=float)
    L = ['# Displaced persons, V7e B0 vs SLG (e3, 9 dev windows x 3 reps, summed)', '', __doc__.split('\n', 1)[1].split('->')[0].strip(), '',
         '| arm | displaced | in FOV | box > 1.2 m | along motion | detector already displaced | detector within 1 m (tracker shifted it) |', '|---|---|---|---|---|---|---|']
    for a in ('B0', 'SLG'):
        S = Counter()
        for r in R:
            if r['arm'] == a: S.update(r['counts'])
        L.append(f"| {a} | {S['displaced']} | {S['in_fov']} | {S['big']} | {S['along']} | {S['det_off']} | {S['det_ok']} |")
    L += ['', '| window | B0 displaced | SLG displaced |', '|---|---|---|']
    for w in DEV:
        f = lambda a: sum(r['counts'].get('displaced', 0) for r in R if r['arm'] == a and r['w'] == w)
        L.append(f'| {w} | {f("B0")} | {f("SLG")} |')
    out.with_suffix('.md').write_text('\n'.join(L) + '\n'); print('\n'.join(L))


if __name__ == '__main__':
    main()
