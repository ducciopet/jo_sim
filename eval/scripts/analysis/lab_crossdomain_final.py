#!/usr/bin/env python3
"""Lab CROSS-DOMAIN baselines (Dell 30/11: ST, EMMC, DFM with CODa weights, CSV in odom frame, 1 rep, baselines_ext/crossdomain/<m>/lab)
scored exactly as lab_baselines_final.py (copied evaluator; CSV state as published, mostly 'dynamic'). Original docstring:
Lab baselines rescored with the FINAL lab evaluator (30/11, laptop request c): the settings of run_own_eval.py as run_final
score_lab used them for SINS v2 (eval/results/final_v2/lab/mocap: GT person dyn 0.3, match 1.0 m, ROI and t_start of its
summary.json, annotated classes person). Baseline outputs: the laptop runs F/F2/F3 on the NAS (baselines_ext/<m>/lab_laptop),
mapped to the mocap frame with SINS v2's alignment (alignment_S2.json: same shared odometry). Baselines publish no class
(annotated-classes has no effect) and no PD state (their boxes are 'dynamic').
Levels: full (SINS main), merged (D+PD one label), dynamic_only. Per rep: sums over the 6 seqs; false/min = FP / (frames/10/60).
Pure evaluation of existing outputs."""
import json, sys, numpy as np
from pathlib import Path
REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / 'eval'), str(REPO / 'eval/adapters'), str(REPO / 'eval/scripts/analysis')]
from harness.gt_mocap import tracks_to_mocap
from harness.metrics import EvalConfig, evaluate
from harness.tracks import read_tracks
from marker_adapter import load_marker_boxes
from points_adapter import load_dynamic_points
from make_final_tables import state_f1
F = REPO / 'eval/results/final_v2/lab/mocap'; X = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_ext')
SEQ = ['20260519_19' + x for x in ('42', '45', '47', '49', '50', '52')]
S = json.load(open(F / 'summary.json')); AL = json.load(open(F / 'alignment_S2.json'))
M = {'lvdot': ('/onboard_detector/dynamic_bboxes', False), 'dynablox': ('/motion_detector/visualization/clusters', True),
     'mdetector': ('/m_detector/point_out', None)}
LV = ('full', 'merged', 'dynamic_only')
def agg(E):
    c = {k: sum(e[k] for e in E) for k in ('tp', 'fp', 'fn', 'idsw', 'idtp', 'num_gt', 'num_pred', 'num_frames')}
    f1 = state_f1(E); C = {}
    for e in E:
        for g, row in e['confusion'].items():
            for p, n in row.items(): C[(g, p)] = C.get((g, p), 0) + n
    pr = {}
    for s in ('dynamic', 'potentially_dynamic'):
        tp = C.get((s, s), 0); row = sum(v for (g, _), v in C.items() if g == s); col = sum(v for (_, p), v in C.items() if p == s)
        pr[s] = dict(P=100 * tp / col if col else None, R=100 * tp / row if row else None, F1=f1[s])
    return dict(MOTA=100 * (1 - (c['fn'] + c['fp'] + c['idsw']) / c['num_gt']), MODA=100 * (1 - (c['fn'] + c['fp']) / c['num_gt']),
                IDF1=100 * 2 * c['idtp'] / (c['num_gt'] + c['num_pred']), recall=100 * c['tp'] / c['num_gt'],
                false_per_min=c['fp'] / (c['num_frames'] / 10 / 60), state=pr, **c)
out = {}
EM = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_out/eagermot_lab_laptop')   # laptop EagerMOT (lab-run, reps a/b/c; inputs ~5 Hz)
ARMS = [(m, 'R1', lambda s, m=m: X / 'crossdomain' / m / 'lab' / f'{s}.csv') for m in ('ST', 'EMMC', 'DFM')]
ARMS += [('EagerMOT', r.upper(), lambda s, r=r: EM / f'eagermot{r}_{s}.csv') for r in 'abc']
for m, rep, path in ARMS:
    E = {l: [] for l in LV}
    for s in SEQ:
        pred = tracks_to_mocap(read_tracks(path(s)), AL['T_mocap_odom'][s], AL['delta'][s])
        gt = read_tracks(F / s / 'gt' / 'tracks.csv')
        for l in LV:
            E[l].append(evaluate(gt, pred, EvalConfig(match_dist=S['match_dist'], roi=tuple(S['roi']), t_start=S['t_start'], label_mode=l,
                                                     annotated_classes=['person'])).to_dict())
    out.setdefault(m, {})[rep] = {l: agg(E[l]) for l in LV}
    out[m][rep + '_per_seq_full'] = {s: dict(MOTA=100 * (1 - (e['fn'] + e['fp'] + e['idsw']) / e['num_gt']), recall=100 * e['tp'] / e['num_gt'],
                                         false_per_min=e['fp'] / (e['num_frames'] / 10 / 60)) for s, e in zip(SEQ, E['full'])}
# SINS v2 from its own metrics.json (same evaluator), same aggregation, 6 reps
for k in range(1, 7):
    t = 'S2' if k == 1 else f'S2r{k}'
    D = [json.load(open(F / s / t / 'metrics.json')) for s in SEQ]
    out.setdefault('SINS v2', {})[t] = {l: agg([d['by_label_mode'][l] for d in D]) for l in LV}
json.dump(out, open(REPO / 'eval/results/final_v2/lab/crossdomain_final_eval.json', 'w'), indent=1)
for l in LV:
    print(f'== level {l}')
    for m, R in out.items():
        r = [v for k, v in R.items() if not k.endswith('per_seq_full')]; mean = lambda f: np.mean([f(x[l]) for x in r]); rng = lambda f: (min(f(x[l]) for x in r), max(f(x[l]) for x in r))
        st = lambda s, k: (lambda x: x['state'][s][k] if x['state'][s][k] is not None and not np.isnan(x['state'][s][k]) else np.nan)
        print(f"{m:9s} reps {len(r)} MOTA {mean(lambda x: x['MOTA']):6.1f} {tuple(round(v,1) for v in rng(lambda x: x['MOTA']))} MODA {mean(lambda x: x['MODA']):6.1f} "
              f"IDF1 {mean(lambda x: x['IDF1']):5.1f} recall {mean(lambda x: x['recall']):5.1f} false/min {mean(lambda x: x['false_per_min']):6.2f} | "
              + ' '.join(f"{s[:3]} P/R/F1 {np.nanmean([st(s,'P')(x[l]) for x in r]):.1f}/{np.nanmean([st(s,'R')(x[l]) for x in r]):.1f}/{np.nanmean([st(s,'F1')(x[l]) for x in r]):.1f}"
                         for s in ('dynamic', 'potentially_dynamic')))
