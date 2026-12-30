#!/usr/bin/env python3
"""Scores of chain_inputs36_aw.sh (rule in its header, written before any score). IA = coda_v22cr on the present windows, IB = coda_v26io on the windows with corrected instants. e4, annotated scans only (--grid scans).
usage (evaluation container): inputs36_score.py <~/datasets_SINS/derived> <out dir>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
D, OUT = sys.argv[1:3]; SETS = {'dev': '0_1 0_2 0_3 10_1 10_2 10_3 10_4 10_5 16_1'.split(), 'unseen': '2_1 2_2 2_3 2_4 3_1 3_2 18_1 18_2 18_3'.split()}; os.makedirs(OUT, exist_ok=True); ARMS = ('IA', 'IB')
def go(x):
    a, w = x; q, k = w.split('_'); it = f'{q}_{"s" if a == "IA" else "t"}{k}'; root = 'inputs30_root' if a == 'IB' else 'frontcal_root' if q in ('0', '10', '16') else 'scan80_root'; C = f'{D}/{root}/derived/coda_windows'; g = f'{D}/{root}/derived/coda_windows_fov/coda{it}_gt.csv'
    if not os.path.exists(g): assert not (a == 'IA' and q in ('0', '10')), g; g = f'{C}/coda{it}_gt.csv'
    o = f'{OUT}/{a}_{w}.json'; r = subprocess.run(['python3', 'eval/coda_eval.py', '--ignore-undefined', '--ignore-order', 'joint', '--grid', 'scans', '--frames', 'all', '--run', f'{D}/sins_final/dev/inputs36_aw/coda/{a}/{it}_r1/{a}_v2_coda{it}', '--gt', g, '--odom', f'{C}/coda{it}_odom', '--out', o], capture_output=True, text=True)
    if r.returncode: sys.exit(f'FAILED {x} {r.stderr[-400:]}')
    return x, json.load(open(o))['metrics']
with ThreadPoolExecutor(int(os.environ.get('NP', 6))) as P: R = dict(P.map(go, [(a, w) for W in SETS.values() for w in W for a in ARMS]))
e = lambda m: m['fp'] + m['fn'] + m['idsw']
for S, W in SETS.items():
    for v in ('full', 'dynamic_only'):
        T = {a: [sum(R[a, w][v][k] for w in W) for k in ('fp', 'fn', 'idsw', 'num_gt')] for a in ARMS}; E = {w: (e(R['IA', w][v]), e(R['IB', w][v])) for w in W}; s = {a: sum(T[a][:3]) for a in ARMS}
        print(f'{S:6s} {v:12s} errors {s["IA"]} -> {s["IB"]} ({100 * (s["IB"] / s["IA"] - 1):+.1f}%) | MOTA {100 * (1 - s["IA"] / T["IA"][3]):.1f} -> {100 * (1 - s["IB"] / T["IB"][3]):.1f} | fewer in {sum(b < a for a, b in E.values())} of 9 | fp fn idsw gt {T["IA"]} -> {T["IB"]} || ' + ', '.join(f'{w} {a}->{b}' for w, (a, b) in E.items()))
        if S == 'unseen' and v == 'full': print('   RULE:', 'HARM (> 1%)' if s['IB'] > 1.01 * s['IA'] else 'GAIN' if s['IB'] <= s['IA'] - 30 and sum(b < a for a, b in E.values()) >= 6 else 'no measurable difference')
