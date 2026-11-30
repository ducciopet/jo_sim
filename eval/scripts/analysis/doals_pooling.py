#!/usr/bin/env python3
"""DOALS point IoU pooling check (30/11, laptop request a). Same 8 seqs x 10 annotated scans, 0.5-20 m, for SINS v2 (S2, 3 reps,
doals_eval.py) and the external PC's baselines (Dynablox x3, M-detector x3, CenterPoint zero-shot 1 / 10 sweeps rule A and B).
Two poolings, from the per-scan TP/FP/FN each method wrote:
  scanmean  per-scan IoU, mean over the 10 scans of a seq, then mean over the 8 seqs (doals_eval.py iou_mean, what SINS reports)
  pooled    TP/(TP+FP+FN) summed over all 80 scans (what the external PC's SUMMARY files report)
also seqpooled (pooled within a seq, then mean of seqs). Pure analysis of existing outputs."""
import json, csv, numpy as np
from pathlib import Path
X = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_ext')
SEQ = ['hauptgebaeude_1', 'hauptgebaeude_2', 'niederdorf_1', 'niederdorf_2', 'station_1', 'station_2', 'shopville_1', 'shopville_2']
def sins(t):
    return {s: [(r['tp'], r['fp'], r['fn']) for r in json.load(open(f'eval/results/final_v2/doals/doals_d/{t}_{s}.json'))['scans']] for s in SEQ}
def dynablox(k):
    return {s: [(int(r['point_TP']), int(r['point_FP']), int(r['point_FN'])) for r in csv.DictReader(open(X / f'dynablox/doals/rep{k}/{s}/scores.csv'))] for s in SEQ}
def mdet(k):
    out = {}
    for s in SEQ:
        L = [l.strip() for l in open(X / f'mdetector/doals/rep{k}/{s}/scores.csv') if l.strip() and not l.startswith('#')]
        out[s] = [(int(x[3]), int(x[5]), int(x[4])) for x in (l.split(',') for l in L)]
    return out
def cpz(d, rule):
    return {s: [(int(r['TP']), int(r['FP']), int(r['FN'])) for r in csv.DictReader(open(X / f'centerpoint_zeroshot/{d}/{s}.score.csv')) if r['rule'] == rule] for s in SEQ}
M = {'SINS v2': [sins(t) for t in ('S2', 'S2r2', 'S2r3')], 'Dynablox': [dynablox(k) for k in (1, 2, 3)], 'M-detector': [mdet(k) for k in (1, 2, 3)],
     'CPZ 1 sweep A': [cpz('doals', 'A_ped_cyc')], 'CPZ 1 sweep B': [cpz('doals', 'B_all')],
     'CPZ 10 sweep A': [cpz('doals_10sweep', 'A_ped_cyc')], 'CPZ 10 sweep B': [cpz('doals_10sweep', 'B_all')]}
iou = lambda a: a[0] / max(1, a.sum()) if a.ndim == 1 else a[:, 0] / np.maximum(1, a.sum(1))
out = {}
gt_ref = None
for name, reps in M.items():
    per = []
    for R in reps:
        assert all(len(R[s]) == 10 for s in SEQ), (name, {s: len(R[s]) for s in SEQ})
        A = {s: np.array(R[s], float) for s in SEQ}
        per.append(dict(scanmean=np.mean([iou(A[s]).mean() for s in SEQ]), seqpooled=np.mean([iou(A[s].sum(0)) for s in SEQ]),
                        pooled=iou(np.concatenate([A[s] for s in SEQ]).sum(0)), seq={s: float(iou(A[s]).mean()) for s in SEQ},
                        gt=[int(A[s][:, 0].sum() + A[s][:, 2].sum()) for s in SEQ]))
    gt_ref = gt_ref or per[0]['gt']
    r = {k: float(np.mean([p[k] for p in per])) for k in ('scanmean', 'seqpooled', 'pooled')}
    r['seq_scanmean'] = {s: float(np.mean([p['seq'][s] for p in per])) for s in SEQ}; r['reps'] = len(per)
    r['gt_points_vs_sins'] = [round(g / h, 4) for g, h in zip(per[0]['gt'], gt_ref)]
    out[name] = r
    print(f"{name:15s} reps {len(per)} | scanmean {100*r['scanmean']:.1f} seqpooled {100*r['seqpooled']:.1f} pooled {100*r['pooled']:.1f} | GT pts ratio vs SINS {min(r['gt_points_vs_sins'])}-{max(r['gt_points_vs_sins'])}")
print('per seq (scanmean, %): ' + ' '.join(s[:5] + s[-1] for s in SEQ))
for name, r in out.items(): print(f'{name:15s} ' + ' '.join(f"{100*r['seq_scanmean'][s]:6.1f}" for s in SEQ))
json.dump(out, open('eval/results/final_v2/doals/doals_pooling.json', 'w'), indent=1)
