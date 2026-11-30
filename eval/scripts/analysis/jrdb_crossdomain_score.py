#!/usr/bin/env python3
"""JRDB (6 seqs) e3 for the cross-domain ST (CenterPoint-CODa + SimpleTrack, Dell 30/11, 1 rep, CSV in odom frame) next to
SINS v2 final (S2/S2r2/S2r3, run_final e3), Dynablox and M-detector (F/F2/F3, laptop_baselines/jrdb).
Same args as run_final's JRDB e3: --ignore-undefined --range 15 --extra-ignore <seq>_pano.csv; CSV baseline state none (MOTA-all).
Matching is 2D (x, y centre distance), so ST's box z (odometry vertical drift, clark1) does not enter the score.
Pooled over the 6 seqs per rep, mean (range) over reps, per-seq MOTA.
usage: jrdb_crossdomain_score.py   -> eval/results/final_v2/jrdb_crossdomain/{e3/ST_<seq>.json, summary.json}"""
import json, subprocess, numpy as np
from pathlib import Path
NAS = Path('/mnt/nas-imperatore/datasets_SINS/derived'); IN = NAS / 'final_inputs/jrdb'; O = Path('eval/results/final_v2/jrdb_crossdomain')
SEQ = 'clark0 clark1 forbes huangb packard2 tressider2'.split(); PY = str(Path.home() / '.venvs/sins_eval/bin/python')
for s in SEQ:
    o = O / 'e3' / f'ST_{s}.json'
    if o.exists(): continue
    o.parent.mkdir(parents=True, exist_ok=True)
    r = subprocess.run([PY, 'eval/coda_eval.py', '--ignore-undefined', '--method', 'simpletrack',
                        '--run', str(NAS / f'baselines_ext/crossdomain/ST/jrdb/{s}.csv'), '--gt', str(IN / f'{s}_gt.csv'),
                        '--odom', str(IN / f'{s}_odom'), '--range', '15', '--extra-ignore', str(IN / f'{s}_pano.csv'), '--out', str(o)],
                       capture_output=True, text=True)
    if r.returncode: print('FAIL ST', s, r.stderr[-300:])
ARMS = {'sins': [{s: f'eval/results/final_v2/jrdb/e3/{t}_{s}.json' for s in SEQ} for t in ('S2', 'S2r2', 'S2r3')],
        'dynablox': [{s: f'eval/results/laptop_baselines/jrdb/dynablox{t}_{s}.json' for s in SEQ} for t in ('F', 'F2', 'F3')],
        'mdetector': [{s: f'eval/results/laptop_baselines/jrdb/mdetector{t}_{s}.json' for s in SEQ} for t in ('F', 'F2', 'F3')],
        'simpletrack': [{s: str(O / 'e3' / f'ST_{s}.json') for s in SEQ}]}
out = {}
for m, reps in ARMS.items():
    per, seqm = [], {}
    for rep in reps:
        M = {s: json.load(open(f))['metrics']['full'] for s, f in rep.items()}
        for s, x in M.items(): seqm.setdefault(s, []).append(100 * x['mota'])
        X = list(M.values()); g = sum(x['num_gt'] for x in X); tp = sum(x['tp'] for x in X); fp = sum(x['fp'] for x in X)
        per.append(dict(MOTA=100 * (1 - (fp + sum(x['fn'] + x['idsw'] for x in X)) / g), MODA=100 * (1 - (fp + sum(x['fn'] for x in X)) / g),
                        recall=100 * tp / g, prec=100 * tp / max(1, tp + fp), IDSW=sum(x['idsw'] for x in X),
                        IDF1=100 * 2 * sum(x['idtp'] for x in X) / (g + sum(x['num_pred'] for x in X))))
    r = {k: [float(np.mean([p[k] for p in per])), float(min(p[k] for p in per)), float(max(p[k] for p in per))] for k in per[0]}
    r['per_seq_mota'] = {s: float(np.mean(v)) for s, v in seqm.items()}; r['reps'] = len(reps); out[m] = r
    print(f'{m:11s} ({len(reps)} reps): ' + ' '.join(f'{k} {v[0]:.1f} ({v[1]:.1f}-{v[2]:.1f})' for k, v in r.items() if k not in ('per_seq_mota', 'reps')))
for b in ('dynablox', 'mdetector', 'simpletrack'):
    w = sum(out['sins']['per_seq_mota'][s] > out[b]['per_seq_mota'][s] for s in SEQ)
    print(f'per-seq MOTA SINS > {b}: {w}/6'); out[f'wins_sins_over_{b}'] = w
json.dump(out, open(O / 'summary.json', 'w'), indent=1)
