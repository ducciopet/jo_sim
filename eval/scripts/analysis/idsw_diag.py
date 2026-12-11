#!/usr/bin/env python3
"""V7c diagnosis (11/12): where do the extra ID switches of the scan leaf (SLX / SLXF vs B0) come from?
Pure analysis of the V7c run outputs on the NAS (derived/sins_final/dev/scanleaf3_dell/coda/<arm>/<w>_r<k>).
Same pipeline as coda_eval.py e3 (--ignore-undefined, defaults otherwise), merged label mode, CLEAR-MOT bookkeeping of
harness.metrics.evaluate, but every ID switch is recorded with:
  cls      GT class (Pedestrian / rider = bike, scooter / vehicle)
  gap      grid steps since that GT object was last matched (1 = consecutive frames: the track changed under a held object)
  old_alive  the previously matched track is still published at this frame; old_d its distance to the GT [m]
  new_age  age of the new track at this frame [s] (< 0.5 s: a newborn track)
  fov      GT row inside the camera FOV (GT in_fov column), rng = robot distance [m]
Classes of event: 'swap' (gap 1, old alive within 2 m: two tracks on one object / exchanged), 'replaced' (gap 1, old gone
or far: track died and a new one took over), 'reacquired' (gap > 1: lost then found with another id).
Also per run: number of published track ids and their median lifetime.
usage: idsw_diag.py [windows...]  -> eval/results/dev/scanleaf/idsw_diag.{json,csv,log}"""
import argparse, json, os, sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
import pandas as pd
REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / 'eval'), str(REPO / 'eval/scripts/analysis')]
import coda_eval as CE   # noqa: E402
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match   # noqa: E402
from harness.tracks import objects   # noqa: E402
NR = os.environ.get('NASROOT', '/mnt/nas-imperatore/datasets_SINS')
N = Path(NR) / 'derived/sins_final/dev/scanleaf3_dell/coda'; W = Path(NR) / 'derived/coda_windows'
OUT = REPO / 'eval/results/dev/scanleaf'
ARMS = ['B0', 'SLX', 'SLXF']
WS = sys.argv[1:] or ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']
win = lambda w: f'coda{w}' if '_' in w else f'coda0_{w}'
tag = lambda a, k: a if k == 1 else f'{a}r{k}'
RIDE = {'Bike', 'Bicycle', 'Scooter', 'Motorcycle', 'Skateboard'}


def args_e3(w, run):
    ap = argparse.Namespace(run=str(run), gt=str(W / f'{win(w)}_gt.csv'), odom=str(W / f'{win(w)}_odom'), topic=None,
                            range=20.0, ignore_dist=1.0, ignore_box=False, min_range=1.2, max_height=2.5, min_pts=1,
                            pd_everywhere=False, camera_only=False, cam_json=None, ignore_gt=None, ignore_undefined=True,
                            dyn_speed=0.3, pd_prev_observable=False, state_buffer=0.0, match_dist=1.0)
    return ap


def one(job):
    a, w, k = job
    d = N / a / f'{w}_r{k}'; run = d / f'{tag(a, k)}_v2_{win(w)}'
    A = args_e3(w, run)
    odom = CE.load_odometry(A.odom); gt, ign, frames, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, frames, odom, CE.odom_ground_z(A.odom), A)
    raw = pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    fovt = {i: (g['t_ns'].to_numpy() / 1e9, (g['in_fov'].astype(str) == 'True').to_numpy()) for i, g in raw.groupby('track_id')}
    cfg = EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(pred, grid, cfg)
    po = objects(pred); birth = po.groupby('track_id')['t_ns'].min().to_dict(); death = po.groupby('track_id')['t_ns'].max().to_dict()
    life = np.array([(death[i] - birth[i]) / 1e9 for i in birth])
    rx = lambda t: (np.interp(t, odom[:, 0], odom[:, 1]), np.interp(t, odom[:, 0], odom[:, 2]))
    last, lastk, ev, ntp = {}, {}, [], 0
    for kk, (tg, gts, ps) in enumerate(zip(grid, G, P)):
        m, _ = _match(gts, ps, 1.0); pos = {p[0]: (p[1], p[2]) for p in ps}
        for i, j, _ in m:
            gid, pid = gts[i][0], ps[j][0]; ntp += 1
            if gid in last and last[gid] != pid:
                x, y = gts[i][1], gts[i][2]; o = last[gid]
                od = float(np.hypot(pos[o][0] - x, pos[o][1] - y)) if o in pos else None
                gap = kk - lastk[gid]
                ft, fv = fovt.get(gid, (np.array([tg]), np.array([False])))
                fov = bool(fv[np.argmin(np.abs(ft - tg))])
                c = cls.get(gid, '?'); c = 'Pedestrian' if c == 'Pedestrian' else ('rider' if c in RIDE else 'vehicle')
                kind = 'reacquired' if gap > 1 else ('swap' if od is not None and od <= 2.0 else 'replaced')
                r = rx(tg)
                ev.append(dict(arm=a, w=w, k=k, t=round(tg - grid[0], 2), gid=gid, cls=c, gap=gap, kind=kind,
                               old=int(o), new=int(pid), old_alive=o in pos, old_d=None if od is None else round(od, 2),
                               new_age=round(tg - birth[pid] / 1e9, 2), fov=fov, rng=round(float(np.hypot(x - r[0], y - r[1])), 1)))
            last[gid] = pid; lastk[gid] = kk
    return dict(arm=a, w=w, k=k, idsw=len(ev), tp=ntp, n_tracks=len(birth), life_med=float(np.median(life)) if len(life) else 0,
                short=int((life < 1.0).sum())), ev


if __name__ == '__main__':
    jobs = [(a, w, k) for w in WS for a in ARMS for k in (1, 2, 3)]
    with ProcessPoolExecutor(6) as ex:
        res = list(ex.map(one, jobs))
    runs = pd.DataFrame([r for r, _ in res]); ev = pd.DataFrame([e for _, es in res for e in es])
    OUT.mkdir(parents=True, exist_ok=True); ev.to_csv(OUT / 'idsw_diag_events.csv', index=False); runs.to_csv(OUT / 'idsw_diag_runs.csv', index=False)
    L = []
    p = lambda s: (L.append(s), print(s))
    p('per arm, mean over reps (sum over windows): IDSW, TP, published tracks, tracks living < 1 s')
    for a in ARMS:
        g = runs[runs.arm == a].groupby('k').sum(numeric_only=True).mean()
        p(f'  {a:5s} IDSW {g.idsw:6.1f}  TP {g.tp:7.0f}  tracks {g.n_tracks:6.0f}  short {g.short:6.0f}')
    p('per window, IDSW mean over reps: ' + ' | '.join(ARMS))
    for w in WS:
        p(f'  {w:6s} ' + '  '.join(f"{runs[(runs.arm == a) & (runs.w == w)].idsw.mean():6.1f}" for a in ARMS))
    for key in ('kind', 'cls', 'fov'):
        p(f'IDSW by {key} (mean per rep):')
        for a in ARMS:
            c = ev[ev.arm == a][key].value_counts() / 3
            p(f'  {a:5s} ' + '  '.join(f'{x}={v:.1f}' for x, v in c.items()))
    p('IDSW by kind x class x fov (mean per rep):')
    t = (ev.groupby(['arm', 'kind', 'cls', 'fov']).size() / 3).unstack('arm').fillna(0).round(1)
    p(t.to_string())
    p('new track age at the switch, share < 0.5 s (newborn): ' + '  '.join(
        f"{a} {(ev[ev.arm == a].new_age < 0.5).mean():.0%}" for a in ARMS))
    p('swap events, median distance old track - GT [m]: ' + '  '.join(
        f"{a} {ev[(ev.arm == a) & (ev.kind == 'swap')].old_d.median():.2f}" for a in ARMS))
    (OUT / 'idsw_diag.log').write_text('\n'.join(L) + '\n')
