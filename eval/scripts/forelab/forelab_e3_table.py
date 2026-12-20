#!/usr/bin/env python3
"""ForeLab rows of tab:res-forelab with the CODa paper definitions (18/12, review by LOQ - SINS paper):
  pdprev: the same pooling on the pdprev view (still agents outside the FOV scored if previously observable)
  MOTA / IDF1 / recall / HOTA: make_final_tables.pooled() on the e3 view ('merged' level, counts summed over the 2 sequences,
                               mean over reps) = tab:res-coda
  D F1, PD P/R/F1, Found, False D/min: coda_state_table.one() definitions on the 'state' view ('full' level) = tab:res-states
Inputs eval/results/forelab/coda_eval/{e3,state}/<tag>_<seq>.json (forelab_e3_eval.sh). -> eval/results/forelab/res_forelab_e3.json"""
import json, sys
from pathlib import Path
import numpy as np
R = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(R / 'eval/scripts/analysis'))
from make_final_tables import pooled   # noqa: E402
D, PD, MISS = 'dynamic', 'potentially_dynamic', 'missed'
import os
# env FORELAB_EVAL (input dir, default eval/results/forelab/coda_eval), FORELAB_RES (output json), FORELAB_EXTRA=1 (Xu+YOLO and
# the CSV trackers ST / EMMC / DFM / EagerMOT, rows present only if their JSONs exist)
E = Path(os.environ.get('FORELAB_EVAL', R / 'eval/results/forelab/coda_eval')); W = ['moving', 'steady']
M = {'SINS': ['S2', 'S2r2', 'S2r3'], 'Dynablox': ['dynabloxF', 'dynabloxF2', 'dynabloxF3'],
     'M-detector': ['mdetectorF', 'mdetectorF2', 'mdetectorF3'], 'LV-DOT': ['lvdotF', 'lvdotF2', 'lvdotF3'],
     'Xu': ['xuF', 'xuF2', 'xuF3']}
if os.environ.get('FORELAB_EXTRA'):
    M.update({'Xu+YOLO': ['xuyoloF', 'xuyoloF2', 'xuyoloF3'], 'CP(CODa)+ST': ['ST'], 'EMMC': ['EMMC'], 'DFM': ['DFM'],
              'EagerMOT': ['eagermota', 'eagermotb', 'eagermotc'], 'UniMT': ['unimta', 'unimtb', 'unimtc']})
    M = {n: t for n, t in M.items() if all((E / 'e3' / f'{x}_{w}.json').exists() for x in t for w in W)}


def state_one(tag):   # = coda_state_table.one, ForeLab paths
    Cf, fpD, nfr = {}, 0, 0
    for w in W:
        m = json.load(open(E / 'state' / f'{tag}_{w}.json'))['metrics']['full']
        for g, row in m['confusion'].items():
            for p, n in row.items(): Cf[(g, p)] = Cf.get((g, p), 0) + n
        fpD += m['fp_by_state'].get(D, 0); nfr += m['num_frames']
    r = {}
    for s in (D, PD):
        tp = Cf.get((s, s), 0); row = sum(n for (g, _), n in Cf.items() if g == s); col = sum(n for (_, p), n in Cf.items() if p == s)
        r[s] = dict(P=100 * tp / col if col else np.nan, R=100 * tp / row if row else np.nan,
                    F1=100 * 2 * tp / (row + col) if row + col else np.nan, gt=row)
    pdrow = sum(n for (g, _), n in Cf.items() if g == PD)
    r['still_found'] = 100 * (1 - Cf.get((PD, MISS), 0) / pdrow) if pdrow else np.nan
    r['falseD_min'] = (fpD + Cf.get((PD, D), 0)) / (nfr / 10 / 60)
    r['num_frames'] = nfr
    return r


out = {}
for n, tags in M.items():
    reps = pooled(E / 'e3', tags, W)
    st = [state_one(t) for t in tags]
    nm = lambda xs: float(np.nanmean(xs)) if len(xs) else None
    out[n] = dict(reps=len(reps), tags=tags,
                  e3={k: nm([r[k] for r in reps]) for k in ('mota', 'idf1', 'recall', 'precision', 'hota')},
                  e3_per_rep={t: {k: r[k] for k in ('mota', 'idf1', 'recall')} for t, r in zip(tags, reps)},
                  state={'D_F1': nm([s[D]['F1'] for s in st]), 'PD_P': nm([s[PD]['P'] for s in st]), 'PD_R': nm([s[PD]['R'] for s in st]),
                         'PD_F1': nm([s[PD]['F1'] for s in st]), 'found': nm([s['still_found'] for s in st]),
                         'falseD_min': nm([s['falseD_min'] for s in st]), 'gt_D_rows': st[0][D]['gt'], 'gt_PD_rows': st[0][PD]['gt'],
                         'num_frames': st[0]['num_frames']})
    pp = pooled(E / 'pdprev', tags, W)   # pdprev view (--pd-prev-observable), as coda_pd_views.py: merged, pooled
    out[n]['pdprev'] = dict({k: nm([r[k] for r in pp]) for k in ('mota', 'idf1', 'recall', 'hota')}, reps=len(pp))
json.dump(out, open(os.environ.get('FORELAB_RES', R / 'eval/results/forelab/res_forelab_e3.json'), 'w'), indent=1)
print(f"{'method':11s}  MOTA  IDF1 recall |  D F1  PD P  PD R PD F1 found falseD/min")
for n, v in out.items():
    e, s = v['e3'], v['state']; f = lambda x: '   --' if x is None or x != x else f'{x:5.1f}'
    print(f"{n:11s} {f(e['mota'])} {f(e['idf1'])} {f(e['recall'])} | {f(s['D_F1'])} {f(s['PD_P'])} {f(s['PD_R'])} {f(s['PD_F1'])} {f(s['found'])} {s['falseD_min']:7.1f}",
          ' per-rep MOTA', [round(r['mota'], 1) for r in v['e3_per_rep'].values()])
print('GT rows (state view, per rep): D', out['SINS']['state']['gt_D_rows'], 'PD', out['SINS']['state']['gt_PD_rows'], 'frames', out['SINS']['state']['num_frames'])
