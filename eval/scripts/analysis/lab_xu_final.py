#!/usr/bin/env python3
"""Xu RGB-D baseline (onboard_detector, LV-DOT family) on the lab with the FINAL lab evaluator (laptop queue 05/12, L7 item 5).
Identical settings and aggregation to lab_baselines_final.py: its header (imports, settings, agg) is executed verbatim, then the
same loop for 'xu' (NAS baselines_ext/xu/lab_laptop/xu{F,F2,F3}_<seq>.bag, /onboard_detector/dynamic_bboxes, ids not persistent,
as LV-DOT). Pure evaluation of existing outputs. -> eval/results/final_v2/lab/xu_eval.json"""
import json
from pathlib import Path
src = (Path(__file__).resolve().parent / 'lab_baselines_final.py').read_text()
exec(compile(src[:src.index('out = {}')], 'lab_baselines_final.py(header)', 'exec'))
out = {}
for rep in ('F', 'F2', 'F3'):
    E = {l: [] for l in LV}
    for s in SEQ:
        boxes = load_marker_boxes(X / 'xu' / 'lab_laptop' / f'xu{rep}_{s}.bag', '/onboard_detector/dynamic_bboxes', persistent_ids=False)
        pred = tracks_to_mocap(boxes, AL['T_mocap_odom'][s], AL['delta'][s]); gt = read_tracks(F / s / 'gt' / 'tracks.csv')
        for l in LV:
            E[l].append(evaluate(gt, pred, EvalConfig(match_dist=S['match_dist'], roi=tuple(S['roi']), t_start=S['t_start'], label_mode=l,
                                                     annotated_classes=['person'])).to_dict())
    out.setdefault('xu_rgbd', {})[rep] = {l: agg(E[l]) for l in LV}
json.dump(out, open(REPO / 'eval/results/final_v2/lab/xu_eval.json', 'w'), indent=1, default=float)
for l in LV:
    r = list(out['xu_rgbd'].values()); m = lambda k: sum(x[l][k] for x in r) / len(r)
    print(f"{l:12s} MOTA {m('MOTA'):6.1f} [{min(x[l]['MOTA'] for x in r):.1f}-{max(x[l]['MOTA'] for x in r):.1f}] MODA {m('MODA'):6.1f} IDF1 {m('IDF1'):5.1f} "
          f"recall {m('recall'):5.1f} false/min {m('false_per_min'):6.2f} | D F1 {[None if x[l]['state']['dynamic']['F1'] is None else round(x[l]['state']['dynamic']['F1'],1) for x in r]}")
