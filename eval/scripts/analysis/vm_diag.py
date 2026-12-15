#!/usr/bin/env python3
"""VM diagnosis (15/12): where does track_vehicle_memory (VM) lose against G0 on CODa dev? Pure analysis of the run outputs
(NAS derived/sins_final/dev/vehmem/coda/{G0,VM}/<w>_r<k>), same e3 pipeline as idsw_diag.py (merged label mode, gate 1 m).
Per window and rep, the GT rows matched by G0 but NOT by VM ("lost"), classified by:
  cls      Pedestrian / rider / vehicle;  moving  GT state dynamic;  fov  GT in_fov
  nveh     distance to the nearest OTHER GT vehicle at that frame [m] (a person / car next to a vehicle: (a) merge or (b) retire)
  near     the nearest VM published box within 3 m: its size (l x w) and whether it is larger than 3 m (swallowed by a vehicle box)
and the VM-only false positives (unmatched VM rows with no unmatched G0 row within 1 m): size and distance to the nearest GT.
usage: vm_diag.py [windows...]  -> eval/results/dev/vehmem/vm_diag_{lost,fp}.csv + vm_diag.log"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
import pandas as pd
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import idsw_diag as D   # noqa: E402
import coda_eval as CE   # noqa: E402
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match   # noqa: E402
D.N = Path(D.NR) / 'derived/sins_final/dev/vehmem/coda'
OUT = Path('eval/results/dev/vehmem')
WS = sys.argv[1:] or ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']
VEH = {'Car', 'Pickup Truck', 'Delivery Truck', 'Utility Vehicle', 'Bus', 'Service Vehicle', 'Golf Cart', 'Cart'}


def frames(a, w, k):
    run = D.N / a / f'{w}_r{k}' / f'{D.tag(a, k)}_v2_{D.win(w)}'
    A = D.args_e3(w, run)
    odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, fr, odom, CE.odom_ground_z(A.odom), A)
    cfg = EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = make_grid(gt, cfg)
    return A, grid, sample_gt(gt, grid, cfg), sample_pred(pred, grid, cfg), pred


def one(job):
    w, k = job
    A, grid, G, Pg, _ = frames('G0', w, k)
    _, grid_v, _, Pv, predv = frames('VM', w, k)
    raw = pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    fovt = {i: (g['t_ns'].to_numpy() / 1e9, (g['in_fov'].astype(str) == 'True').to_numpy()) for i, g in raw.groupby('track_id')}
    size = {}
    for r in predv.itertuples():
        size[(int(r.track_id), int(r.t_ns))] = (r.l, r.w)
    pv_t = predv.groupby('track_id')
    lost, fps = [], []
    for kk, (tg, gts) in enumerate(zip(grid, G)):
        if kk >= len(Pv):
            break
        mg, _ = _match(gts, Pg[kk], 1.0); mv, dv = _match(gts, Pv[kk], 1.0)
        got_g = {i for i, _, _ in mg}; got_v = {i for i, _, _ in mv}
        vehs = [(x, y) for gid, x, y, _ in gts if cls.get(gid) in VEH]
        for i in got_g - got_v:
            gid, x, y, st = gts[i]
            c = cls.get(gid, '?'); c = 'Pedestrian' if c == 'Pedestrian' else ('rider' if c in D.RIDE else 'vehicle')
            others = [np.hypot(x - vx, y - vy) for vx, vy in vehs if (vx, vy) != (x, y)]
            ft, fv = fovt.get(gid, (np.array([tg]), np.array([False])))
            near_d, near_l = np.inf, np.nan
            for j, (pid, px, py, _) in enumerate(Pv[kk]):
                d = np.hypot(px - x, py - y)
                if d < near_d and d <= 3.0:
                    g = pv_t.get_group(pid); r = g.iloc[np.argmin(np.abs(g.t_ns.to_numpy() / 1e9 - tg))]
                    near_d, near_l = d, max(r.l, r.w)
            lost.append(dict(w=w, k=k, t=round(tg - grid[0], 1), gid=gid, cls=c, moving=st == 'dynamic',
                             fov=bool(fv[np.argmin(np.abs(ft - tg))]), nveh=round(min(others), 1) if others else None,
                             near_d=None if np.isinf(near_d) else round(near_d, 2), near_len=None if np.isnan(near_l) else round(near_l, 1)))
        used_v = {j for _, j, _ in mv}; used_g = {j for _, j, _ in mg}
        free_g = [(px, py) for j, (_, px, py, _) in enumerate(Pg[kk]) if j not in used_g]
        for j, (pid, px, py, _) in enumerate(Pv[kk]):
            if j in used_v or any(np.hypot(px - gx, py - gy) <= 1.0 for gx, gy in free_g):
                continue
            g = pv_t.get_group(pid); r = g.iloc[np.argmin(np.abs(g.t_ns.to_numpy() / 1e9 - tg))]
            dg = min((np.hypot(px - x, py - y) for _, x, y, _ in gts), default=np.inf)
            fps.append(dict(w=w, k=k, t=round(tg - grid[0], 1), pid=int(pid), len=round(max(r.l, r.w), 1),
                            gt_d=None if np.isinf(dg) else round(dg, 1)))
    return lost, fps


if __name__ == '__main__':
    with ProcessPoolExecutor(4) as ex:
        res = list(ex.map(one, [(w, k) for w in WS for k in (1, 2, 3)]))
    lost = pd.DataFrame([x for l, _ in res for x in l]); fp = pd.DataFrame([x for _, f in res for x in f])
    lost.to_csv(OUT / 'vm_diag_lost.csv', index=False); fp.to_csv(OUT / 'vm_diag_fp.csv', index=False)
    L = []; p = lambda s: (L.append(s), print(s))
    p('rows matched by G0, not by VM (mean per rep):')
    p((lost.groupby('w').size() / 3).round(1).to_string())
    p('by class x moving x fov (mean per rep):')
    p((lost.groupby(['cls', 'moving', 'fov']).size() / 3).round(1).to_string())
    p('lost rows with another GT vehicle within 3 m: %.0f%%' % (100 * (lost.nveh.fillna(99) <= 3).mean()))
    p('lost rows whose nearest VM box (<= 3 m) is longer than 3 m (swallowed by a vehicle box): %.0f%%; no VM box within 3 m: %.0f%%' % (
        100 * (lost.near_len.fillna(0) > 3).mean(), 100 * lost.near_d.isna().mean()))
    p('per window, lost rows by class (mean per rep):')
    p((lost.groupby(['w', 'cls']).size() / 3).unstack().fillna(0).round(1).to_string())
    p('VM-only FP rows (mean per rep) by window: ' + (fp.groupby('w').size() / 3).round(1).to_string().replace('\n', ' | '))
    p('VM-only FP length: <1 m %.0f%%, 1-3 m %.0f%%, >3 m %.0f%%; within 2 m of a GT agent %.0f%%' % (
        100 * (fp.len < 1).mean(), 100 * ((fp.len >= 1) & (fp.len <= 3)).mean(), 100 * (fp.len > 3).mean(), 100 * (fp.gt_d.fillna(99) <= 2).mean()))
    (OUT / 'vm_diag.log').write_text('\n'.join(L) + '\n')
