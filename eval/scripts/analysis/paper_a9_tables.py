#!/usr/bin/env python3
"""Paper items L1 + A9 (laptop queue 05/12): pooled CODa tables, SINS v2 vs baselines, with make_final_tables.py's pooled()
and verdict() (merged level, reps mean and range, exact sign + permutation on windows, sequence bootstrap only with >= 10 seqs),
plus pooled IDSW and the annotated-frame counts. Pure analysis of existing coda_eval JSONs (no runs).
Splits / views:
  unseen 2/3/18 (9 windows): pdprev (L1) and e3, all frames and testing frames (test/)
  dev (9 tuning windows, CODa 0/10/16) and exposed 11/12 (6 windows): e3, all and testing frames
Inputs: SINS v2 = final_v2/coda{,_new}/<view> (S2 reps; dev 5 reps, others 3, as the laptop's spec_coda_*.json);
SINS v1 = final/coda{,_new}/<view> (SF reps); baselines unseen = NAS baselines_ext/eval_final/coda_new/<view> (scored by the frozen
paper-v1 coda_eval), dev/11-12 = eval/results/coda_e3 (as the laptop's tables_coda_dev_1112). Files are linked into a scratch dir
with one naming <TAG>_<window>.json. EMMC/DBX/MDET on dev and 11/12: rescored 05/12 into final_v2/analysis/a9_rescore with the
current coda_eval (args from each JSON's stored config, GT/odom from NAS coda_windows) to get HOTA; fp/fn/idsw/num_gt identical to
the originals in all 90 files. EM, ST, DFM, LV-DOT dev outputs are not on this PC/NAS: no HOTA for them on dev/11-12. -> eval/results/final_v2/analysis/a9_tables.json"""
import json, os, sys, tempfile
from pathlib import Path
import numpy as np
sys.path.insert(0, 'eval/scripts/analysis')
from make_final_tables import pooled, verdict   # noqa: E402
R = Path('eval/results').resolve(); NB = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_ext/eval_final/coda_new')
NEW = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(); DEV = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split()
EXP = '11_w1 11_w2 11_w3 12_w1 12_w2 12_w3'.split()
reps = lambda b, n: [b] + [f'{b}r{k}' for k in range(2, n + 1)]
BU = {'SINS v1': reps('SF', 3), 'EMMC': ['EMMC'], 'EagerMOT (1 cam)': ['EM'], 'CenterPoint CODa + SimpleTrack': ['ST'],
      'CenterPoint zero-shot 10 sc.': ['CPZ10'], 'CenterPoint zero-shot 1 sc.': ['CPZ1'], 'DeepFusionMOT': ['DFM'],
      'LV-DOT': ['LVDOTF', 'LVDOTF2', 'LVDOTF3'], 'Dynablox': ['DBXF', 'DBXF2', 'DBXF3'], 'M-detector': ['MDETF', 'MDETF2', 'MDETF3']}
BD = {'SINS v1': reps('SF', 5), 'EMMC': ['EMMC'], 'EagerMOT (1 cam)': ['EM'], 'CenterPoint CODa + SimpleTrack': ['ST'],
      'CenterPoint zero-shot 10 sc.': ['CPZ10'], 'CenterPoint zero-shot 1 sc.': ['CPZ1'], 'DeepFusionMOT': ['DFM'], 'LV-DOT': ['LVDOT'],
      'Dynablox': ['DBX'], 'M-detector': ['MDET']}
BE = dict(BD, **{'SINS v1': reps('SF', 3)})
RS = R / 'final_v2/analysis/a9_rescore'   # EMMC, DBX, MDET dev + 11/12 e3 rescored 05/12 with the current coda_eval (HOTA)
TMP = Path(tempfile.mkdtemp(prefix='a9_', dir=os.environ.get('TMPDIR')))


def link(name, sub, W, sins, s2dir, v1dir, bdir, bwin, base):
    d = TMP / name / sub; d.mkdir(parents=True, exist_ok=True)
    for w in W:
        for t in sins:
            src = s2dir / sub / f'{t}_{w}.json'
            if src.exists(): os.symlink(src, d / f'{t}_{w}.json')
        for name_, tags in base.items():
            for t in tags:
                src = (v1dir / sub / f'{t}_{w}.json') if name_ == 'SINS v1' else (bdir(sub) / f'{t}_{bwin(w)}.json')
                rs = RS / sub / f'{t}_{w}.json'
                if name_ != 'SINS v1' and rs.exists(): src = rs     # rescored with hota_alpha, identical fp/fn/idsw/num_gt (checked)
                if src.exists(): os.symlink(src, d / f'{t}_{w}.json')
    return d


def table(d, W, sins, base):
    def extra(tags):
        out = []
        for t in tags:
            fs = [d / f'{t}_{w}.json' for w in W]
            if not all(f.exists() for f in fs): continue
            ms = [json.load(open(f))['metrics']['merged'] for f in fs]
            out.append(dict(idsw=sum(m['idsw'] for m in ms), frames=sum(m['num_frames'] for m in ms), num_gt=sum(m['num_gt'] for m in ms),
                            fp=sum(m['fp'] for m in ms)))
        return out
    s = pooled(d, sins, W); rows = []
    for name, tags in [('SINS v2', sins)] + list(base.items()):
        r = pooled(d, tags, W)
        if not r: rows.append(dict(name=name, missing=True)); continue
        x = extra(tags)
        m = lambda k: dict(mean=float(np.nanmean([q[k] for q in r])), min=float(np.nanmin([q[k] for q in r])), max=float(np.nanmax([q[k] for q in r])))
        rows.append(dict(name=name, reps=len(r), **{k: m(k) for k in ('mota', 'idf1', 'hota', 'deta', 'assa', 'recall', 'precision', 'f1d', 'f1pd')},
                         idsw=dict(mean=float(np.mean([q['idsw'] for q in x])), min=min(q['idsw'] for q in x), max=max(q['idsw'] for q in x)),
                         false_per_min=float(np.mean([q['fp'] / (q['frames'] / 600) for q in x])),
                         verdict_sins_vs=None if name == 'SINS v2' else verdict(s, r, W)))
    fr = extra(sins)[0]
    return dict(windows=W, annotated_frames=fr['frames'], gt_objects=fr['num_gt'], rows=rows)


F = R / 'final_v2'; V1 = R / 'final'
out = {}
for view in ('pdprev', 'e3'):
    for sub in ('', 'test'):
        v = view + ('/test' if sub else '')
        d = link('unseen', v, NEW, reps('S2', 3), F / 'coda_new', V1 / 'coda_new', lambda s: NB / s, lambda w: f'coda{w}', BU)
        out[f'unseen {v}'] = table(d, NEW, reps('S2', 3), BU)
for sub in ('e3', 'e3/test'):
    d = link('dev', sub, DEV + EXP, reps('S2', 5), F / 'coda', V1 / 'coda', lambda s: R / 'coda_e3' / s[3:],  lambda w: w, BD)
    out[f'dev {sub}'] = table(d, DEV, reps('S2', 5), BD)
    out[f'exposed 11/12 {sub}'] = table(d, EXP, reps('S2', 3), BE)
o = R / 'final_v2/analysis/a9_tables.json'; json.dump(dict(rule=__doc__, tables=out), open(o, 'w'), indent=1, default=float)
for k, t in out.items():
    print(f'== {k}: {len(t["windows"])} windows, annotated frames {t["annotated_frames"]}, GT objects {t["gt_objects"]}')
    print(f'   {"method":32s} {"MOTA":>6s} {"HOTA":>6s} {"IDF1":>6s} {"rec":>6s} {"prec":>6s} {"IDSW":>6s} {"F1D":>6s} {"F1PD":>6s} fp/min verdict')
    for r in t['rows']:
        if r.get('missing'): print(f'   {r["name"]:32s} (no JSONs)'); continue
        v = r['verdict_sins_vs']; vs = '' if v is None else f'{v["verdict"]} {v["wins"]}/{v["n"]}' + (f' CI {v["ci"]}' if v['ci'] else '')
        print(f'   {r["name"]:32s} {r["mota"]["mean"]:6.1f} {r["hota"]["mean"]:6.1f} {r["idf1"]["mean"]:6.1f} {r["recall"]["mean"]:6.1f} '
              f'{r["precision"]["mean"]:6.1f} {r["idsw"]["mean"]:6.0f} {r["f1d"]["mean"]:6.1f} {r["f1pd"]["mean"]:6.1f} {r["false_per_min"]:6.0f} {vs}')
