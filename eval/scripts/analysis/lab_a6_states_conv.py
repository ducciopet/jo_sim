#!/usr/bin/env python3
"""LAB RESCORING 10/12 (user OK): as lab_a6_states.py, but the trackers that export no state of their own (ST, EMMC, DFM,
EagerMOT: 'dynamic' on every row) get the SAME speed-derived state as on CODa (coda_eval.convert_states; MODE env = debounced
(primary, 0.5 s speed + 3-output debounce) or raw). Box baselines and SINS unchanged. Outputs *_conv_<mode>.
Paper item A6 (laptop queue 05/12): lab per-state analysis on the S2 lab finals, SINS v2 (6 reps) and the baselines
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
REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / 'eval'), str(REPO / 'eval/adapters'), str(REPO / 'eval/scripts/analysis')]
from rosbags.highlevel import AnyReader   # noqa: E402
from harness.gt_mocap import tracks_to_mocap   # noqa: E402
from harness.metrics import EvalConfig, evaluate, make_grid, sample_gt, sample_pred, sample_pred_ignorable, _match, _mcc   # noqa: E402
from harness.ros_io import load_mocap   # noqa: E402
from harness.tracks import read_tracks, objects   # noqa: E402
from marker_adapter import load_marker_boxes   # noqa: E402
import os  # noqa: E402
from coda_eval import convert_states   # noqa: E402
MODE = os.environ.get('MODE', 'debounced')
CV = lambda df: convert_states(df, MODE)
from points_adapter import load_dynamic_points   # noqa: E402
F = REPO / 'eval/results/final_v2/lab/mocap'; X = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_ext')
LQ = Path('/mnt/nas-imperatore/datasets_SINS/derived/lab_qualisys'); EM = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_out/eagermot_lab_laptop')
SEQ = ['20260519_19' + x for x in ('42', '45', '47', '49', '50', '52')]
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


def prf(C, s):
    tp = C.get(s, {}).get(s, 0); row = sum(C.get(s, {}).values()); col = sum(C.get(g, {}).get(s, 0) for g in C)
    p = 100 * tp / col if col else None; r = 100 * tp / row if row else None
    return dict(P=p, R=r, F1=2 * p * r / (p + r) if p and r else (0.0 if row and col else None), gt_rows=row, pred_matched=col)


out, TL = {}, None
nchg = {s: sum(int(a != b) for gid, g in GEO[s]['gt'].groupby('track_id') if gid >= 0 for a, b in zip(g.sort_values('t_ns')['state'][:-1], g.sort_values('t_ns')['state'][1:])) for s in SEQ}
TSEQ = max(nchg, key=nchg.get)
for name, reps in M.items():
    R = []
    for tag, load in reps:
        E, C, grp, stops = [], {}, {x: {} for x in ('in', 'out')}, []
        for s in SEQ:
            pred = load(s)
            e = evaluate(GEO[s]['gt'], pred, CFG).to_dict(); E.append(e)
            for gs, row in e['confusion'].items():
                for p, n in row.items(): C.setdefault(gs, {}).setdefault(p, 0); C[gs][p] += n
            tl = [] if (name == 'SINS v2' and tag == 'S2' and s == TSEQ) else None
            gp, st, fpt, nfr = frame_pass(s, pred, tl); stops += st
            assert fpt == e['fp'] and nfr == e['num_frames'], (name, tag, s, fpt, e['fp'], nfr, e['num_frames'])
            grp['in']['frames'] = grp['in'].get('frames', 0) + nfr; grp['out']['frames'] = grp['out'].get('frames', 0) + nfr
            if tl is not None: TL = tl
            for f in gp:
                for k2, v in gp[f].items(): grp[f][k2] = grp[f].get(k2, 0) + v
        c = {k: sum(e[k] for e in E) for k in ('tp', 'fp', 'fn', 'idsw', 'idtp', 'num_gt', 'num_pred', 'num_frames')}
        Cm = {g: {p: n for p, n in row.items() if p != 'missed'} for g, row in C.items()}
        fov = {f: dict(gt_person_frames=v['gt'], recall=100 * v['found'] / v['gt'] if v['gt'] else None,
                       label_acc=100 * v['label_ok'] / v['gt'] if v['gt'] else None,
                       D_rows=v['D'], D_correct=100 * v['D_ok'] / v['D'] if v['D'] else None,
                       PD_rows=v['PD'], PD_correct=100 * v['PD_ok'] / v['PD'] if v['PD'] else None,
                       false_per_min=v['fp'] / (v['frames'] / 600)) for f, v in grp.items()}
        dec = [x for x in stops if x != 'censored']
        R.append(dict(tag=tag, MOTA=100 * (1 - (c['fp'] + c['fn'] + c['idsw']) / c['num_gt']), IDF1=100 * 2 * c['idtp'] / (c['num_gt'] + c['num_pred']),
                      recall=100 * c['tp'] / c['num_gt'], false_per_min=c['fp'] / (c['num_frames'] / 600), idsw=c['idsw'],
                      states={k: prf(C, s_) for k, s_ in (('D', D), ('PD', PD), ('S', ST))},
                      mcc=_mcc({g: {p: Cm.get(g, {}).get(p, 0) for p in (D, PD, ST)} for g in (D, PD, ST)}, [D, PD, ST]),
                      confusion=C, fov=fov, stops=dict(n=len(stops), censored=len(stops) - len(dec),
                                                      same_rate=100 * sum(x == 'same' for x in dec) / len(dec) if dec else None)))
    out[name] = dict(reps=R)
    num = lambda f: [f(r) for r in R if f(r) is not None and not (isinstance(f(r), float) and np.isnan(f(r)))]
    mm = lambda f: (lambda v: dict(mean=float(np.mean(v)), min=float(min(v)), max=float(max(v))) if v else None)(num(f))
    out[name]['mean'] = dict(MOTA=mm(lambda r: r['MOTA']), IDF1=mm(lambda r: r['IDF1']), recall=mm(lambda r: r['recall']),
                             false_per_min=mm(lambda r: r['false_per_min']), mcc=mm(lambda r: r['mcc']),
                             **{f'{s_}_{k}': mm(lambda r, s_=s_, k=k: r['states'][s_][k]) for s_ in ('D', 'PD', 'S') for k in ('P', 'R', 'F1')},
                             **{f'{f}_{k}': mm(lambda r, f=f, k=k: r['fov'][f][k]) for f in ('in', 'out') for k in ('recall', 'label_acc', 'D_correct', 'PD_correct', 'false_per_min')},
                             stop_same=mm(lambda r: r['stops']['same_rate']))
    a = out[name]['mean']; g = lambda k: '  n/a' if a[k] is None else f"{a[k]['mean']:5.1f}"
    print(f"{name:10s} MOTA {g('MOTA')} IDF1 {g('IDF1')} f/min {g('false_per_min')} MCC {'n/a' if a['mcc'] is None else round(a['mcc']['mean'], 3)} | "
          f"D P/R/F1 {g('D_P')}/{g('D_R')}/{g('D_F1')} PD {g('PD_P')}/{g('PD_R')}/{g('PD_F1')} | in rec {g('in_recall')} lab {g('in_label_acc')} PDok {g('in_PD_correct')} f/m {g('in_false_per_min')} "
          f"| out rec {g('out_recall')} lab {g('out_label_acc')} PDok {g('out_PD_correct')} f/m {g('out_false_per_min')} | stop same {g('stop_same')} (n {R[0]['stops']['n']})", flush=True)
res = dict(rule=__doc__, hfov_deg=float(np.degrees(HF)), timeline_seq=TSEQ, gt_state_changes=nchg,
           methods=out)
json.dump(res, open(REPO / f'eval/results/final_v2/lab/a6_states_conv_{MODE}.json', 'w'), indent=1, default=float)
import csv   # noqa: E402
with open(REPO / f'eval/results/final_v2/lab/a6_timeline_{TSEQ}_conv_{MODE}.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(TL[0])); w.writeheader(); w.writerows(TL)
print('timeline', TSEQ, len(TL), 'rows; HFOV', round(float(np.degrees(HF)), 1))
