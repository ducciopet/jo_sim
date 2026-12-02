#!/usr/bin/env python3
"""D2 (Dell 01/12): run-to-run spread of the cross-domain ST (CenterPoint-CODa + SimpleTrack). Scores the repeat
derived/baselines_ext/crossdomain_rep2/ST/{kitti,jrdb,doals} with exactly the scorer and args of run 1, into NEW folders:
  KITTI  e3 camera-only --ignore-undefined, 40/25/20 m (kitti_baselines_score.py)  -> final_v2/kitti_baselines_rep2/{e3,e3_r25,e3_r20}/ST_<seq>.json
  JRDB   e3 --ignore-undefined --range 15 --extra-ignore pano (jrdb_crossdomain_score.py) -> final_v2/jrdb_crossdomain_rep2/e3/ST_<seq>.json
  DOALS  doals_eval.py --method simpletrack, unfiltered CSV (rule B; = rule A on run 1)   -> final_v2/doals/crossdomain_st_rep2/ST_B_<seq>.json
Lab: final CSVs byte-identical to run 1 (6/6, Dell README), spread 0, not rescored.
Run 1 is read from its existing folders, never rewritten. Summary: pooled metric run 1 vs repeat, per-item differences.
-> eval/results/final_v2/crossdomain_rep2_summary.json"""
import json, subprocess, numpy as np
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
NAS = Path('/mnt/nas-imperatore/datasets_SINS/derived'); X2 = NAS / 'baselines_ext/crossdomain_rep2/ST'; PY = str(Path.home() / '.venvs/sins_eval/bin/python')
R = Path('eval/results/final_v2')
KS = [f'{i:04d}' for i in range(21)]; JS = 'clark0 clark1 forbes huangb packard2 tressider2'.split()
DS = 'hauptgebaeude_1 hauptgebaeude_2 niederdorf_1 niederdorf_2 station_1 station_2 shopville_1 shopville_2'.split()
K1 = {'40': R / 'kitti_baselines/e3', '25': R / 'kitti_baselines/e3_r25', '20': R / 'kitti_baselines/e3_r20'}
K2 = {k: R / 'kitti_baselines_rep2' / v.name for k, v in K1.items()}
J1, J2 = R / 'jrdb_crossdomain/e3', R / 'jrdb_crossdomain_rep2/e3'; D1, D2 = R / 'doals/crossdomain_st', R / 'doals/crossdomain_st_rep2'

def job(cmd, o):
    if o.exists(): return
    o.parent.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(cmd + ['--out', str(o)], capture_output=True, text=True)
    if r.returncode: print('FAIL', o, r.stderr[-300:], flush=True)

J = []
I = NAS / 'final_inputs/kitti'
for s in KS:
    for rng, o in K2.items():
        J.append(([PY, 'eval/coda_eval.py', '--ignore-undefined', '--method', 'simpletrack', '--run', str(X2 / f'kitti/{s}.csv'), '--gt', str(I / f'{s}_gt.csv'),
                   '--odom', str(I / f'{s}_odom'), '--camera-only', '--cam-json', str(I / f'{s}_cam.json'), '--range', rng, '--points-min-cluster', '20'], o / f'ST_{s}.json'))
I = NAS / 'final_inputs/jrdb'
for s in JS:
    J.append(([PY, 'eval/coda_eval.py', '--ignore-undefined', '--method', 'simpletrack', '--run', str(X2 / f'jrdb/{s}.csv'), '--gt', str(I / f'{s}_gt.csv'),
               '--odom', str(I / f'{s}_odom'), '--range', '15', '--extra-ignore', str(I / f'{s}_pano.csv')], J2 / f'ST_{s}.json'))
I = NAS / 'final_inputs/doals'
for s in DS:
    J.append(([PY, 'eval/doals_eval.py', '--run', str(X2 / f'doals/{s}.csv'), '--method', 'simpletrack', '--bag', str(I / s), '--odom', str(I / f'{s}_odom'),
               '--gt', str(I / f'{s}_doals_gt.json')], D2 / f'ST_B_{s}.json'))
with ThreadPoolExecutor(6) as ex: list(ex.map(lambda j: job(*j), J))

def mota(folder, seqs):
    M = {s: json.load(open(folder / f'ST_{s}.json'))['metrics']['full'] for s in seqs}
    g = sum(x['num_gt'] for x in M.values())
    return 100 * (1 - sum(x['fp'] + x['fn'] + x['idsw'] for x in M.values()) / g), {s: 100 * x['mota'] for s, x in M.items()}
def doals(folder):
    D = {s: json.load(open(folder / f'ST_B_{s}.json')) for s in DS}
    sc = [x for d in D.values() for x in d['scans']]; tp, fp, fn = (sum(x[k] for x in sc) for k in ('tp', 'fp', 'fn'))
    return dict(scanmean=100 * float(np.mean([d['iou_mean'] for d in D.values()])), pooled=100 * tp / (tp + fp + fn)), {s: 100 * d['iou_mean'] for s, d in D.items()}
out = {}
for name, (a, b) in {**{f'kitti_mota_{r}': ((K1[r], KS), (K2[r], KS)) for r in K1}, 'jrdb_mota': ((J1, JS), (J2, JS))}.items():
    p1, s1 = mota(*a); p2, s2 = mota(*b); d = {s: s2[s] - s1[s] for s in s1}
    out[name] = dict(run1=p1, rep2=p2, diff=p2 - p1, per_seq_diff=d, max_abs_seq_diff=max(map(abs, d.values())))
    print(f'{name:14s} run1 {p1:6.2f} rep2 {p2:6.2f} diff {p2 - p1:+.2f} | max |seq diff| {out[name]["max_abs_seq_diff"]:.2f}')
p1, s1 = doals(D1); p2, s2 = doals(D2); d = {s: s2[s] - s1[s] for s in s1}
out['doals_iou'] = dict(run1=p1, rep2=p2, per_seq_diff=d, max_abs_seq_diff=max(map(abs, d.values())))
print(f'doals_iou      run1 scanmean {p1["scanmean"]:.2f} pooled {p1["pooled"]:.2f} | rep2 scanmean {p2["scanmean"]:.2f} pooled {p2["pooled"]:.2f} | max |seq diff| {out["doals_iou"]["max_abs_seq_diff"]:.3f}')
out['lab'] = 'final CSVs byte-identical to run 1 (6/6): spread 0'
json.dump(out, open(R / 'crossdomain_rep2_summary.json', 'w'), indent=1)
