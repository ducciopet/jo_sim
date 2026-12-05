#!/usr/bin/env python3
"""Paper item A3 (laptop queue 05/12): velocity accuracy (eval/analysis/velocity_eval.py) on KITTI and JRDB, SINS v2 finals
(3 reps, rerun per selected.json; 'own' = published Kalman velocity, 'derived' = causal 0.5 s displacement) and the tracker
baselines with tracks (CODa-trained CenterPoint + SimpleTrack, EagerMOT-MC, DeepFusionMOT: their CSVs carry no vx,vy, so
'derived' only; EMMC/DFM exist on KITTI only). Same view as e3: KITTI camera-only 40 m (--cam-json), JRDB 15 m with the
panorama-only objects ignored (--extra-ignore pano). Dynablox / M-detector not included (no track velocity; M-detector
publishes points). Per-run JSONs then pooled per method (velocity_eval --pool). Pure analysis of existing outputs.
-> eval/results/final_v2/velocity/{kitti,jrdb}_<method>_pooled.json, per-run under velocity/runs/"""
import json, subprocess
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
N = Path('/mnt/nas-imperatore/datasets_SINS/derived'); I = N / 'final_inputs'; X = N / 'baselines_ext/crossdomain'
O = Path('eval/results/final_v2/velocity'); PY = str(Path.home() / '.venvs/sins_eval/bin/python'); VE = 'eval/analysis/velocity_eval.py'
DS = {'kitti': [f'{i:04d}' for i in range(21)], 'jrdb': 'clark0 clark1 forbes huangb packard2 tressider2'.split()}


def view(ds, s):
    if ds == 'kitti': return ['--range', '40', '--camera-only', '--cam-json', str(I / f'kitti/{s}_cam.json')]
    return ['--range', '15', '--extra-ignore', str(I / f'jrdb/{s}_pano.csv')]


J, P = [], {}
for ds, seqs in DS.items():
    for s in seqs:
        base = [PY, VE, '--gt-csv', str(I / f'{ds}/{s}_gt.csv'), '--odom', str(I / f'{ds}/{s}_odom')] + view(ds, s)
        for k in (1, 2, 3):
            t = 'S2' if k == 1 else f'S2r{k}'; d = N / f'sins_final_v2/{ds}/{s}_r{k}'; f = d / 'selected.json'
            if f.exists() and json.load(open(f)).get('use') == 'rerun': d = N / f'sins_final_v2/{ds}/{s}_r{k}_rerun'
            o = O / f'runs/{ds}/SINS_{t}_{s}.json'; J.append(base + ['--run', str(d / f'{t}_v2_{ds}_{s}'), '--out', str(o)]); P.setdefault((ds, 'SINS_v2'), []).append(o)
        for m in ('ST', 'EMMC', 'DFM'):
            c = X / m / ds / f'{s}.csv'
            if c.exists():
                o = O / f'runs/{ds}/{m}_{s}.json'; J.append(base + ['--run', str(c), '--method', 'csv', '--out', str(o)]); P.setdefault((ds, m), []).append(o)


def job(c):
    o = Path(c[-1]); o.parent.mkdir(parents=True, exist_ok=True)
    if o.exists(): return
    r = subprocess.run(c, capture_output=True, text=True)
    if r.returncode: print('FAIL', o, r.stderr[-400:], flush=True)


with ThreadPoolExecutor(8) as ex: list(ex.map(job, J))
for (ds, m), fs in P.items():
    fs = [str(f) for f in fs if f.exists()]
    o = O / f'{ds}_{m}_pooled.json'
    subprocess.run([PY, VE, '--pool', *fs, '--out', str(o)], capture_output=True, text=True)
    r = json.load(open(o))
    for k in ('own', 'derived'):
        x = r[k]; mv = x.get('moving', {}); st = x.get('still', {})
        print(f"{ds:5s} {m:8s} {k:7s} runs {len(fs):2d} cov matched {x.get('matched_moving')} with_vel {x.get('with_velocity_moving')} | "
              f"speed err med {mv.get('speed_err_median')} p90 {mv.get('speed_err_p90')} bias {mv.get('speed_bias')} | heading med {mv.get('heading_err_median_deg')} "
              f"p90 {mv.get('heading_err_p90_deg')} | still spurious {st.get('spurious_motion_share')} (n mov {mv.get('n')}, still {st.get('n')})", flush=True)
