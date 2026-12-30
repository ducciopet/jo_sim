#!/usr/bin/env python3
"""Fixed grid (paper) against scan grid, side by side, from the tables_views.py / ablation_views.json of two folders.
usage: grid_compare.py <fixed dir> <scans dir> [out.txt]"""
import json, sys
from pathlib import Path
A, B = (Path(x) for x in sys.argv[1:3]); a, b = (json.load(open(x / 'tables_views.json')) for x in (A, B)); L = []
say = lambda s: (L.append(s), print(s)); rank = lambda t, k: sorted(t, key=lambda m: -t[m][k])
for n in a:
    if n not in b or 'ForeLab' in n or not isinstance(a[n], dict): continue
    v = next(iter(a[n].values()))
    if isinstance(v, dict) and 'mota' in v:
        say(f'\n== {n}: MOTA | HOTA | IDF1 | recall | precision | IDSW | gt | windows, sequences won by SINS   (fixed -> scans)')
        for m, x in a[n].items():
            y = b[n][m]; say(f"  {m:12s} " + ' | '.join(f'{x[k]:6.1f} ->{y[k]:6.1f}' for k in ('mota', 'hota', 'idf1', 'recall', 'precision')) + f" | {x['idsw']:.0f} -> {y['idsw']:.0f} | {x['gt']} -> {y['gt']}" + (f" | {x['wins']}/{x['n']} -> {y['wins']}/{y['n']}, {x['seq_wins']}/{x['n_seq']} -> {y['seq_wins']}/{y['n_seq']}" if 'wins' in x else ''))
        for k in ('mota', 'hota', 'idf1'):
            p, q = rank(a[n], k), rank(b[n], k)
            if p != q: say(f'  RANKING {k} CHANGES: {" > ".join(p)}  ->  {" > ".join(q)}')
    elif isinstance(v, dict) and 'D_F1' in v:
        say(f'\n== {n}: D F1 matched, all | PD P | PD R | PD F1 matched, all | found | false D/min   (fixed -> scans)')
        for m, x in a[n].items(): y = b[n][m]; say(f"  {m:12s} " + ' | '.join(f'{x[k]:6.1f} ->{y[k]:6.1f}' for k in ('D_F1', 'D_F1_all', 'PD_P', 'PD_R', 'PD_F1', 'PD_F1_all', 'found', 'falseD_min')))
        for k in ('D_F1', 'PD_F1'):
            p, q = rank(a[n], k), rank(b[n], k)
            if p != q: say(f'  RANKING {k} CHANGES: {" > ".join(p)}  ->  {" > ".join(q)}')
for n in ('LV-DOT without IDSW, unseen e3', 'DFM FOV', 'SINS still rows CODa unseen', 'SINS still rows JRDB'): say(f'\n== {n}: {a[n]}\n   -> {b[n]}')
a, b = (json.load(open(x / 'ablation_views.json')) for x in (A, B)); hz = lambda c: 'yes' if c['ci95'] and (c['ci95'][0] > 0 or c['ci95'][1] < 0) else 'no'
for v in a:
    say(f'\n== ablation {v}: arm - SINS [95% CI], CI excludes zero   (fixed -> scans)')
    for arm in a[v]:
        for sp in a[v][arm]:
            x, y = a[v][arm][sp], b[v][arm][sp]; g = lambda c: f"{c['diff']:+6.2f} {[round(q, 2) for q in c['ci95']] if c['ci95'] else '-'} p {c['p_perm']:.3f} arm {c['arm']:.1f} SINS {c['s2']:.1f}"
            say(f"  {arm} {sp:7s} {g(x)} {hz(x)}  ->  {g(y)} {hz(y)}" + ('   <-- CHANGES' if hz(x) != hz(y) else ''))
if len(sys.argv) > 3: Path(sys.argv[3]).write_text('\n'.join(L) + '\n')
