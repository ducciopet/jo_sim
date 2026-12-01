#!/usr/bin/env python3
"""Velocity accuracy (eval/analysis/velocity_eval.py) of the lab baselines, 1/12 (laptop request; scoring of existing outputs).
Predictions built exactly as the final lab evaluator builds them (lab_baselines_final.py / lab_crossdomain_final.py):
mocap frame via alignment_S2.json, GT = final_v2/lab/mocap/<seq>/gt/tracks.csv. Baselines publish no velocity: 'derived' only.
Per method: pooled over seqs x reps, plus per-seq stats (for paired tests). SINS v2 reference: final_v2/velocity/lab_sins_v2_pooled_36runs.json.
-> eval/results/final_v2/velocity/lab_baselines.json"""
import json, sys
import pandas as pd
from pathlib import Path
REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / 'eval'), str(REPO / 'eval/adapters'), str(REPO / 'eval/analysis')]
from harness.gt_mocap import tracks_to_mocap
from harness.tracks import read_tracks
from marker_adapter import load_marker_boxes
from points_adapter import load_dynamic_points
from velocity_eval import with_velocities, match_pairs, stats
F = REPO / 'eval/results/final_v2/lab/mocap'; X = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_ext')
EM = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_out/eagermot_lab_laptop')
SEQ = ['20260519_19' + x for x in ('42', '45', '47', '49', '50', '52')]
AL = json.load(open(F / 'alignment_S2.json'))
BAG = {'LV-DOT': ('lvdot', '/onboard_detector/dynamic_bboxes', False), 'Dynablox': ('dynablox', '/motion_detector/visualization/clusters', True),
       'M-detector': ('mdetector', '/m_detector/point_out', None)}
ARMS = [(n, r, (lambda s, m=m, t=t, i=i, r=r: (load_dynamic_points(X / m / 'lab_laptop' / f'{m}{r}_{s}.bag', t) if i is None else
                                              load_marker_boxes(X / m / 'lab_laptop' / f'{m}{r}_{s}.bag', t, persistent_ids=i))))
        for n, (m, t, i) in BAG.items() for r in ('F', 'F2', 'F3')]
ARMS += [(m, 'R1', lambda s, m=m: read_tracks(X / 'crossdomain' / m / 'lab' / f'{s}.csv')) for m in ('ST', 'EMMC', 'DFM')]
ARMS += [('EagerMOT', r.upper(), lambda s, r=r: read_tracks(EM / f'eagermot{r}_{s}.csv')) for r in 'abc']
out, pairs = {}, {}
for name, rep, load in ARMS:
    for s in SEQ:
        pred = tracks_to_mocap(load(s), AL['T_mocap_odom'][s], AL['delta'][s])
        g, p = with_velocities(read_tracks(F / s / 'gt' / 'tracks.csv'), pred)
        df = match_pairs(g, p, 1.0)
        pairs.setdefault(name, []).append(df)
        out.setdefault(name, {}).setdefault('per_seq', {}).setdefault(s, []).append(stats(df, 'derived'))
for name, L in pairs.items():
    out[name]['pooled_derived'] = stats(pd.concat(L, ignore_index=True), 'derived')
    m = out[name]['pooled_derived']; mv = m.get('moving', {}); st = m.get('still', {})
    print(f"{name:10s} runs {len(L):2d} matched_moving {m.get('matched_moving')} with_vel {m.get('with_velocity_moving')} | speed err med {mv.get('speed_err_median')} "
          f"p90 {mv.get('speed_err_p90')} bias {mv.get('speed_bias')} heading med {mv.get('heading_err_median_deg')} | still spurious {st.get('spurious_motion_share')}")
(REPO / 'eval/results/final_v2/velocity').mkdir(parents=True, exist_ok=True)
json.dump(out, open(REPO / 'eval/results/final_v2/velocity/lab_baselines.json', 'w'), indent=1)
