#!/usr/bin/env python3
"""KITTI tracking (21 seqs) e3 for Dynablox and M-detector (3 reps, run_kitti_tracking_campaign.sh), ST, EMMC, DFM cross-domain (CODa-trained, Dell, 1 rep) next to SINS v2 final (S2, 3 reps):
camera-only, --ignore-undefined, range 40 (run_final), 25 m and 20 m (like-for-like for Dynablox, max_range 20). M-detector dynamic points clustered with min 20 points
(HDL-64E ~120k points/scan, like CODa's OS1-128). Baselines publish no state: every output counts as dynamic (MOTA-all).
Pooled over the 21 seqs per rep (sum of errors / sum of GT), mean (range) over reps, per-seq MOTA.
usage: kitti_baselines_score.py [--no-score]   -> eval/results/final_v2/kitti_baselines/{e3,e3_r25,e3_r20}/<tag>_<seq>.json, summary.json"""
import json, os, sys, subprocess, numpy as np
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
NAS = Path('/mnt/nas-imperatore/datasets_SINS/derived'); IN = NAS / 'final_inputs/kitti'; O = Path(os.environ.get('KB_OUT', 'eval/results/final_v2/kitti_baselines'))
XD = os.environ.get('KB_XD', 'crossdomain')   # D1 01/12: KB_XD=crossdomain_motofix KB_OUT=.../kitti_baselines_motofix (EMMC/DFM class-map fix, Dell)
B = Path('bags'); SEQ = [f'{i:04d}' for i in range(21)]; PY = str(Path.home() / '.venvs/sins_eval/bin/python')
def runs():
    J = []
    for m in ('dynablox', 'mdetector'):
        for t in ('K', 'K2', 'K3'):
            for s in SEQ: J.append((m, f'{m}{t}', s, B / f'{m}_out/{m}{t}_kitti_{s}.bag'))
    for k in (1, 2, 3):
        t = 'S2' if k == 1 else f'S2r{k}'
        for s in SEQ:
            f = NAS / f'sins_final_v2/kitti/{s}_r{k}/selected.json'; rr = f.exists() and json.load(open(f)).get('use') == 'rerun'
            J.append(('sins', t + ('_rerun' if rr else ''), s, NAS / f'sins_final_v2/kitti/{s}_r{k}{"_rerun" if rr else ""}/{t}_v2_kitti_{s}'))
    for s in SEQ: J.append(('simpletrack', 'ST', s, NAS / f'baselines_ext/crossdomain/ST/kitti/{s}.csv'))   # Dell 30/11, CODa weights, 1 rep
    for m, t in (('eagermot', 'EMMC'), ('deepfusionmot', 'DFM')):   # Dell 01/12, CODa-trained, 2D = yolo2d_kitti, 1 rep
        for s in SEQ: J.append((m, t, s, NAS / f'baselines_ext/{XD}/{t}/kitti/{s}.csv'))
    return J
def score(j):
    m, t, s, run = j
    for rng, sub in (('40', 'e3'), ('25', 'e3_r25'), ('20', 'e3_r20')):
        o = O / sub / f'{t}_{s}.json'
        if m == 'sins' and rng == '40': continue          # run_final's own score (final_v2/kitti/e3)
        if o.exists(): continue
        o.parent.mkdir(parents=True, exist_ok=True)
        r = subprocess.run([PY, 'eval/coda_eval.py', '--ignore-undefined', '--method', m, '--run', str(run), '--gt', str(IN / f'{s}_gt.csv'),
                            '--odom', str(IN / f'{s}_odom'), '--camera-only', '--cam-json', str(IN / f'{s}_cam.json'), '--range', rng,
                            '--points-min-cluster', '20', '--out', str(o)], capture_output=True, text=True)
        if r.returncode: print('FAIL', t, s, rng, r.stderr[-300:])
def load(m, t, s, rng):
    if m == 'sins' and rng == '40': return json.load(open(f"eval/results/final_v2/kitti/e3/{t.replace('_rerun', '')}_{s}{'_rerun' if t.endswith('_rerun') else ''}.json"))['metrics']['full']
    return json.load(open(O / {'40': 'e3', '25': 'e3_r25', '20': 'e3_r20'}[rng] / f'{t}_{s}.json'))['metrics']['full']
if '--no-score' not in sys.argv:
    with ThreadPoolExecutor(6) as ex: list(ex.map(score, runs()))
J = runs(); out = {}
for m in ('sins', 'dynablox', 'mdetector', 'simpletrack', 'eagermot', 'deepfusionmot'):
    for rng in ('40', '25', '20'):
        per, seqm = [], {}
        tags = sorted({t.replace('_rerun', '') for mm, t, _, _ in J if mm == m})
        for tg in tags:
            M = [load(m, t, s, rng) for mm, t, s, _ in J if mm == m and t.replace('_rerun', '') == tg]
            for (mm, t, s, _), x in zip([j for j in J if j[0] == m and j[1].replace('_rerun', '') == tg], M): seqm.setdefault(s, []).append(100 * x['mota'])
            g = sum(x['num_gt'] for x in M); tp = sum(x['tp'] for x in M); fp = sum(x['fp'] for x in M)
            per.append(dict(MOTA=100 * (1 - (fp + sum(x['fn'] + x['idsw'] for x in M)) / g), MODA=100 * (1 - (fp + sum(x['fn'] for x in M)) / g),
                            recall=100 * tp / g, prec=100 * tp / max(1, tp + fp), IDSW=sum(x['idsw'] for x in M),
                            IDF1=100 * 2 * sum(x['idtp'] for x in M) / (g + sum(x['num_pred'] for x in M))))
        r = {k: [float(np.mean([p[k] for p in per])), float(min(p[k] for p in per)), float(max(p[k] for p in per))] for k in per[0]}
        r['per_seq_mota'] = {s: float(np.mean(v)) for s, v in seqm.items()}; out.setdefault(m, {})[rng] = r
        print(f'{m:9s} @{rng} m: ' + ' '.join(f'{k} {v[0]:.1f} ({v[1]:.1f}-{v[2]:.1f})' for k, v in r.items() if k != 'per_seq_mota'))
for rng in ('40', '25', '20'):
    for b in ('dynablox', 'mdetector', 'simpletrack', 'eagermot', 'deepfusionmot'):
        w = sum(out['sins'][rng]['per_seq_mota'][s] > out[b][rng]['per_seq_mota'][s] for s in SEQ)
        print(f'per-seq MOTA@{rng} SINS > {b}: {w}/21'); out[f'wins_sins_over_{b}_{rng}'] = w
json.dump(out, open(O / 'summary.json', 'w'), indent=1)
