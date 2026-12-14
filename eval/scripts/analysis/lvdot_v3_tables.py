#!/usr/bin/env python3
"""LV-DOT v3 (D8, faithful input) rows for tab:res-coda / tab:res-states (paper session request 14/12), same helpers as paper_a9_tables.py
(make_final_tables.pooled/verdict: merged level, mean of reps, exact sign test on per-window error, SINS mean of 3 reps vs LV-DOT mean of 3).
SINS v2 = eval/results/final_v2/coda_new (unseen) and final_v2/coda (exposed 11/12), tags S2, S2r2, S2r3; LV-DOT = review/lvdot_v3, tags
LVDOTV3F{,2,3} (window names coda<w> linked to <w>). Views: e3 all frames and testing frames; state (debounced) for D F1 / false D per min.
-> eval/results/final_v2/review/lvdot_v3/tables.{json,md}"""
import json, os, sys, tempfile
from pathlib import Path
import numpy as np
sys.path.insert(0, 'eval/scripts/analysis')
from make_final_tables import pooled, verdict   # noqa
R = Path('eval/results/final_v2').resolve(); L = R / 'review/lvdot_v3'
NEW = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(); EXP = '11_w1 11_w2 11_w3 12_w1 12_w2 12_w3'.split()
S2 = ['S2', 'S2r2', 'S2r3']; LV = ['LVDOTV3F', 'LVDOTV3F2', 'LVDOTV3F3']
TMP = Path(tempfile.mkdtemp(prefix='lv3_', dir='/tmp/claude-1000/-home-duccio-Desktop-jo-sim-sins/6b5f28fe-4bd1-41ab-95fb-b1ee18ac2c62/scratchpad'))


def link(name, view, W, sdir):
    d = TMP / name / view; d.mkdir(parents=True, exist_ok=True)
    for w in W:
        for t in S2:
            if (sdir / view / f'{t}_{w}.json').exists(): os.symlink(sdir / view / f'{t}_{w}.json', d / f'{t}_{w}.json')
        for t in LV:
            if (L / view / f'{t}_coda{w}.json').exists(): os.symlink(L / view / f'{t}_coda{w}.json', d / f'{t}_{w}.json')
    return d


def extra(d, t, W):
    ms = [json.load(open(d / f'{t}_{w}.json'))['metrics']['merged'] for w in W]
    return sum(m['idsw'] for m in ms), sum(m['fp'] for m in ms) / (sum(m['num_frames'] for m in ms) / 600)


out, md = {}, []
for split, W, sdir in (('unseen', NEW, R / 'coda_new'), ('exposed 11/12', EXP, R / 'coda')):
    for view in ('e3', 'e3/test', 'state'):
        d = link(split.split()[0], view, W, sdir); s = pooled(d, S2, W); l = pooled(d, LV, W)
        if not s or not l: md.append(f'{split} {view}: missing JSONs (SINS {len(s)}, LV-DOT {len(l)} reps)'); continue
        v = verdict(s, l, W); row = {}
        for name, r, tags in (('SINS', s, S2), ('LV-DOT', l, LV)):
            ex = [extra(d, t, W) for t in tags]
            row[name] = {k: float(np.mean([q[k] for q in r])) for k in ('mota', 'hota', 'recall', 'precision', 'idf1', 'f1d', 'f1pd')}
            row[name]['idsw'] = float(np.mean([e[0] for e in ex])); row[name]['fp_per_min'] = float(np.mean([e[1] for e in ex]))
        out[f'{split} {view}'] = dict(rows=row, sins_vs_lvdot=v)
        md.append(f'## {split} — {view} ({len(W)} windows, 3 reps each)')
        md.append('| method | MOTA | HOTA | recall | precision | IDSW | D F1 | PD F1 | false/min |'); md.append('|---|---|---|---|---|---|---|---|---|')
        for n_, q in row.items():
            md.append(f"| {n_} | {q['mota']:.1f} | {q['hota']:.1f} | {q['recall']:.1f} | {q['precision']:.1f} | {q['idsw']:.0f} | {q['f1d']:.1f} | {q['f1pd']:.1f} | {q['fp_per_min']:.0f} |")
        md.append(f"SINS vs LV-DOT: wins {v['wins']}/{v['n']}, exact sign p = {v['p_sign']}, permutation p = {v['p_perm']} ({v['verdict']})\n")
json.dump(out, open(L / 'tables.json', 'w'), indent=1, default=float); (L / 'tables.md').write_text('\n'.join(md) + '\n'); print('\n'.join(md))
