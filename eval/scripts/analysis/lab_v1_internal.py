#!/usr/bin/env python3
"""Internal baseline (laptop request 05/12): the previous LV-DOT-derived system (jo_detector / onboard_detector_v2, "v1") on the 6
lab sequences, scored with the A6 evaluator (lab_a6_states.py, executed verbatim: same EvalConfig from final_v2/lab/mocap/summary.json,
same GT, frame pass, states, FOV, stops), only the method list replaced. Scoring only, no runs.
Input: eval/results/own_r9a/<seq>/v1/tracks.csv (r9a campaign, laptop run of 14/10, topic /jo_detector/tracked_dynamic_obstacles,
method commit e2bd34ae dirty), already in the mocap frame with its own alignment (alignment per tag, as every method). Its GT file is
byte-identical to final_v2/lab/mocap/<seq>/gt/tracks.csv (checked). CAVEATS: 1 rep only; dirty commit; raw bags no longer exist
(laptop bags/replay/eval_r9a/v1_* are empty), so the run cannot be re-aligned or re-checked. v1 also publishes STATIC tracks.
-> eval/results/final_v2/lab/v1_internal_eval.json"""
from pathlib import Path
REPO = Path(__file__).resolve().parents[3]
src = (REPO / 'eval/scripts/analysis/lab_a6_states.py').read_text()
head, tail = src.split('out, TL = {}, None', 1)
tail = 'out, TL = {}, None' + tail.split('res = dict(rule=__doc__', 1)[0]
g = dict(__file__=str(REPO / 'eval/scripts/analysis/lab_a6_states.py'), __name__='a6')
exec(compile(head, 'lab_a6_states.py[head]', 'exec'), g)
R9 = REPO / 'eval/results/own_r9a'
g['M'] = {'v1 jo_detector (r9a)': [('V1', lambda s: g['read_tracks'](R9 / s / 'v1' / 'tracks.csv'))]}
exec(compile(tail, 'lab_a6_states.py[loop]', 'exec'), g)
import json   # noqa: E402
json.dump(dict(rule=__doc__, a6_rule=g['__doc__'], hfov_deg=float(g['np'].degrees(g['HF'])), methods=g['out']),
          open(REPO / 'eval/results/final_v2/lab/v1_internal_eval.json', 'w'), indent=1, default=float)
