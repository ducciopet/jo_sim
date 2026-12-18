#!/usr/bin/env python3
"""ForeLab (18/12/2026) ROS1 baselines scored exactly as the May lab (lab_baselines_final.py / lab_xu_final.py): the header of
lab_baselines_final.py (imports, agg, topics) is executed verbatim, then the same loop with the ForeLab paths: GT tracks and
SINS's alignment (alignment_S2.json, same mocap odometry) from the SINS scoring bags/forelab_loq/eval/sins_v1 (run_own_eval.py:
posestamped, Casco_, Jo, person, dyn 0.3, match 1.0 m, its ROI). Baseline bags: bags/forelab_loq/ros1_out/<m><rep>_forelab_<seq>.bag.
Methods whose 6 bags are not all there are skipped (printed). Pure evaluation. -> bags/forelab_loq/eval/baselines_eval.json
usage: forelab_baselines_eval.py [methods...]"""
import json, sys
from pathlib import Path
src = (Path(__file__).resolve().parents[1] / 'analysis' / 'lab_baselines_final.py').read_text()
exec(compile(src[:src.index('out = {}')], 'lab_baselines_final.py(header)', 'exec'))
FL = REPO / 'bags/forelab_loq'; F = FL / 'eval/sins_v1'
S = json.load(open(F / 'summary.json')); AL = json.load(open(F / 'alignment_S2.json'))
NAME = {'20261215_153744': 'moving', '20261215_151943': 'steady'}
M['xu'] = ('/onboard_detector/dynamic_bboxes', False)
methods = sys.argv[1:] or ['dynablox', 'mdetector', 'xu', 'lvdot']
outp = FL / 'eval/baselines_eval.json'
out = json.load(open(outp)) if outp.exists() else {}
for m in [x for x in methods if x != 'SINS']:
    topic, ids = M[m]
    bags = {(rep, s): FL / 'ros1_out' / f'{m}{rep}_forelab_{NAME[s]}.bag' for rep in ('F', 'F2', 'F3') for s in S['sequences']}
    miss = [str(b) for b in bags.values() if not b.exists()]
    if miss:
        print('skip', m, 'missing', miss); continue
    out[m] = {}
    for rep in ('F', 'F2', 'F3'):
        E = {l: [] for l in LV}; per = {}
        for s in S['sequences']:
            b = bags[(rep, s)]
            boxes = load_dynamic_points(b, topic) if ids is None else load_marker_boxes(b, topic, persistent_ids=ids)
            pred = tracks_to_mocap(boxes, AL['T_mocap_odom'][s], AL['delta'][s]); gt = read_tracks(F / s / 'gt' / 'tracks.csv')
            for l in LV:
                r = evaluate(gt, pred, EvalConfig(match_dist=S['match_dist'], roi=tuple(S['roi']), t_start=S['t_start'], label_mode=l,
                                                  annotated_classes=['person'])).to_dict()
                E[l].append(r); per.setdefault(NAME[s], {})[l] = agg([r])
        out[m][rep] = {l: agg(E[l]) for l in LV}; out[m][rep]['per_seq'] = per
        print(m, rep, 'full MOTA %.1f IDF1 %.1f recall %.1f false/min %.2f' % tuple(out[m][rep]['full'][k] for k in ('MOTA', 'IDF1', 'recall', 'false_per_min')),
              '| ' + ' '.join('%s MOTA %.1f' % (q, per[q]['full']['MOTA']) for q in per), flush=True)
    json.dump(out, open(outp, 'w'), indent=1, default=float)
# SINS from its own metrics.json (same evaluator), same aggregation, as lab_baselines_final.py does for SINS v2
if 'SINS' in methods or not sys.argv[1:]:
    out['SINS'] = {}
    for t in ('S2', 'S2r2', 'S2r3'):
        D = {s: json.load(open(F / s / t / 'metrics.json')) for s in S['sequences']}
        out['SINS'][t] = {l: agg([d['by_label_mode'][l] for d in D.values()]) for l in LV}
        out['SINS'][t]['per_seq'] = {NAME[s]: {l: agg([d['by_label_mode'][l]]) for l in LV} for s, d in D.items()}
        print('SINS', t, 'full MOTA %.1f IDF1 %.1f recall %.1f false/min %.2f' % tuple(out['SINS'][t]['full'][k] for k in ('MOTA', 'IDF1', 'recall', 'false_per_min')), flush=True)
    json.dump(out, open(outp, 'w'), indent=1, default=float)
