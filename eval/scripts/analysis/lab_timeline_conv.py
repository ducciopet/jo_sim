"""LAB RESCORING 10/12: trackers with the CODa speed-derived state (MODE env). Derived from jo_sim_sins eval/scripts/analysis/lab_a6_states.py (frozen paper-v2 outputs): per-method timeline of one lab sequence (default 20260519_1950)."""
#!/usr/bin/env python3
"""Paper item A6 (laptop queue 05/12): lab per-state analysis on the S2 lab finals, SINS v2 (6 reps) and the baselines
(their published state: box baselines publish D only, tracker CSVs their own state). Pure evaluation of existing outputs.
Evaluator = the final lab evaluator (harness.metrics.evaluate, label_mode full, match 1 m, ROI/t_start of
final_v2/lab/mocap/summary.json, annotated classes person, GT dyn 0.3), predictions in the mocap frame (SINS: its
final_v2/lab/mocap/<seq>/<tag>/tracks.csv; baselines mapped with alignment_S2.json as lab_baselines_final.py / velocity).
Per method (sums over 6 seqs per rep, then mean / range over reps):
  - per-state P / R / F1 for D (moving), PD (still but movable), S (static label given to a person); recall counts misses;
  - false reports per minute (FP / (frames/10/60)), IDF1, MOTA, MCC of the pooled matched confusion (D/PD/S);
  - inside vs outside the colour camera FOV (fov_eval.py definition: GT bearing in the robot frame within half the
    camera_info HFOV and range <= 6 m; robot = mocap body JO, yaw corrected by alignment T_base_JO): per group frames,
    recall, label accuracy, D and PD recall-as-correct-state; FP per minute of the whole time, split by the FP's own bearing
    (in + out = the total false/min; checked equal to evaluate()'s FP and frame count);
  - identity across stops (GT D -> PD): matched id in the last 1 s before vs first match after: same / switch / censored.
Timeline: per-frame GT vs SINS v2 rep 1 for the seq with the most GT D<->PD changes -> final_v2/lab/a6_timeline_<seq>.csv.
-> eval/results/final_v2/lab/a6_states.json"""
import json, sys
from pathlib import Path
import numpy as np
REPO = Path('/home/duccio/Desktop/jo_sim_sins')
sys.path[:0] = [str(REPO / 'eval'), str(REPO / 'eval/adapters'), str(REPO / 'eval/scripts/analysis')]
from rosbags.highlevel import AnyReader   # noqa: E402
from harness.gt_mocap import tracks_to_mocap   # noqa: E402
from harness.metrics import EvalConfig, evaluate, make_grid, sample_gt, sample_pred, sample_pred_ignorable, _match, _mcc   # noqa: E402
from harness.ros_io import load_mocap   # noqa: E402
from harness.tracks import read_tracks, objects   # noqa: E402
from marker_adapter import load_marker_boxes   # noqa: E402
from points_adapter import load_dynamic_points   # noqa: E402
import os  # noqa: E402
from coda_eval import convert_states   # noqa: E402
CV = lambda df: convert_states(df, os.environ.get('MODE', 'debounced'))
F = REPO / 'eval/results/final_v2/lab/mocap'; X = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_ext')
LQ = Path('/mnt/nas-imperatore/datasets_SINS/derived/lab_qualisys'); EM = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_out/eagermot_lab_laptop')
SEQ = [sys.argv[2] if len(sys.argv) > 2 else '20260519_1950']
S = json.load(open(F / 'summary.json')); AL = json.load(open(F / 'alignment_S2.json'))
CFG = EvalConfig(match_dist=S['match_dist'], roi=tuple(S['roi']), t_start=S['t_start'], label_mode='full', annotated_classes=['person'])
D, PD, ST = 'dynamic', 'potentially_dynamic', 'static'
BAG = {'LV-DOT': ('lvdot', '/onboard_detector/dynamic_bboxes', False), 'Dynablox': ('dynablox', '/motion_detector/visualization/clusters', True),
       'M-detector': ('mdetector', '/m_detector/point_out', None)}
M = {'SINS v2': [(t, lambda s, t=t: read_tracks(F / s / t / 'tracks.csv')) for t in ['S2'] + [f'S2r{k}' for k in range(2, 7)]]}
for n, (m, t, i) in BAG.items():
    M[n] = [(r, lambda s, m=m, t=t, i=i, r=r: tracks_to_mocap(load_dynamic_points(X / m / 'lab_laptop' / f'{m}{r}_{s}.bag', t) if i is None else
                                                            load_marker_boxes(X / m / 'lab_laptop' / f'{m}{r}_{s}.bag', t, persistent_ids=i),
                                                            AL['T_mocap_odom'][s], AL['delta'][s])) for r in ('F', 'F2', 'F3')]
for m in ('ST', 'EMMC', 'DFM'):
    M[m] = [('R1', lambda s, m=m: tracks_to_mocap(CV(read_tracks(X / 'crossdomain' / m / 'lab' / f'{s}.csv')), AL['T_mocap_odom'][s], AL['delta'][s]))]
M['EagerMOT'] = [(r.upper(), lambda s, r=r: tracks_to_mocap(CV(read_tracks(EM / f'eagermot{r}_{s}.csv')), AL['T_mocap_odom'][s], AL['delta'][s])) for r in 'abc']


def hfov(seq):
    with AnyReader([LQ / 'bags_benchmark' / f'duccio_test_{seq}_0']) as r:
        for c, _, raw in r.messages([c for c in r.connections if c.topic == '/front_camera/camera/color/camera_info']):
            m = r.deserialize(raw, c.msgtype); return 2 * np.arctan(m.width / 2 / m.k[0])


wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi


def infov(s, k, x, y):
    g = GEO[s]; dx, dy = x - g['rx'][k], y - g['ry'][k]
    return bool(abs(wrap(np.arctan2(dy, dx) - g['ryaw'][k])) <= HF / 2 and np.hypot(dx, dy) <= 6.0)


def keep_mask(s):
    """evaluate()'s skip_missing_gt mask: frames where a GT track is inside its span but has no sample are skipped."""
    g = GEO[s]; spans = {gid: (x['t_ns'].min() / 1e9, x['t_ns'].max() / 1e9) for gid, x in objects(g['gt']).groupby('track_id')}
    return [all(gid in {q[0] for q in g['G'][k]} for gid, (a, b) in spans.items() if a <= t <= b) for k, t in enumerate(g['grid'])]


def frame_pass(s, pred, timeline=None):
    """Same sampling, ignore rule and frame mask as harness.metrics.evaluate; returns in/out counts, FP split by bearing."""
    g = GEO[s]; P = sample_pred(pred, g['grid'], CFG); IGN = sample_pred_ignorable(pred, g['grid'], CFG); keep = g['keep']
    grp = {x: dict(gt=0, found=0, label_ok=0, D=0, D_ok=0, PD=0, PD_ok=0, fp=0) for x in ('in', 'out')}
    hist = {}; fp_tot = 0; nfr = 0
    for k, (gts, ps, ign) in enumerate(zip(g['G'], P, IGN)):
        if not keep[k]: continue
        nfr += 1
        mt, _ = _match(gts, ps, CFG.match_dist)
        mg = {i: j for i, j, _ in mt}; mp = {j for _, j, _ in mt}
        for i, (gid, x, y, st) in enumerate(gts):
            f = 'in' if infov(s, k, x, y) else 'out'; a = grp[f]
            a['gt'] += 1; a['D'] += st == D; a['PD'] += st == PD
            j = mg.get(i); pst = ps[j][3] if j is not None else None
            if j is not None:
                a['found'] += 1; a['label_ok'] += pst == st; a['D_ok'] += pst == st == D; a['PD_ok'] += pst == st == PD
            hist.setdefault(gid, []).append((g['grid'][k], ps[j][0] if j is not None else None, st))
            if timeline is not None:
                timeline.append(dict(t_s=round(g['grid'][k] - g['grid'][0], 2), gt_id=gid, gt_state=st, in_fov=f == 'in',
                                     sins_state=pst or 'missed', sins_id=ps[j][0] if j is not None else -1))
        for j, p in enumerate(ps):
            if j in mp or p[0] in ign: continue
            grp['in' if infov(s, k, p[1], p[2]) else 'out']['fp'] += 1; fp_tot += 1
    stops = []
    for gid, h in hist.items():
        for n in range(1, len(h)):
            if h[n - 1][2] == D and h[n][2] == PD:
                pre = [x[1] for x in h[:n] if h[n][0] - x[0] <= 1.0 and x[1] is not None]
                if not pre: continue
                nxt = next((x[1] for x in h[n:] if x[1] is not None), None)
                stops.append('censored' if nxt is None else ('same' if nxt == pre[-1] else 'switch'))
    return grp, stops, fp_tot, nfr


HF = hfov(SEQ[0]); GEO = {}
for s in SEQ:
    gt = read_tracks(F / s / 'gt' / 'tracks.csv'); grid = make_grid(gt, CFG)
    jo = load_mocap(str(LQ / 'qualysis' / f'duccio_qualisys_{s}_0'))['JO']
    k = np.searchsorted(jo[:, 0], grid).clip(0, len(jo) - 1)
    GEO[s] = dict(gt=gt, grid=grid, G=sample_gt(gt, grid, CFG), rx=jo[k, 1], ry=jo[k, 2], ryaw=jo[k, 4] - AL['T_base_JO'][2])
    GEO[s]['keep'] = keep_mask(s)



import csv
# Per-frame label of the person for every method, first run of each, on the timeline sequence of a6_states.json.
# Same sampling, matching and frame mask as the evaluator (frame_pass); read-only on jo_sim results.
s = SEQ[0]; rows = {}
for name, reps in M.items():
    tag, load = reps[0]; tl = []
    frame_pass(s, load(s), tl); rows[name] = tl
    print(name, tag, len(tl))
t = [r['t_s'] for r in rows['SINS v2']]
with open(sys.argv[1], 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['t_s', 'gt'] + list(rows))
    for k in range(len(t)):
        w.writerow([t[k], rows['SINS v2'][k]['gt_state']] + [rows[n][k]['sins_state'] for n in rows])
