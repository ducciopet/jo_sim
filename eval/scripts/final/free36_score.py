#!/usr/bin/env python3
"""Scores of chain_free36_aw.sh (rule in its header, written before any score). FA = coda_v26io, FB = coda_v27fb (track_free_before_share 0.5), both on the windows with corrected instants. e4, annotated scans only.
usage (evaluation container): free36_score.py <~/datasets_SINS/derived> <out dir>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
D, OUT = sys.argv[1:3]; SETS = {'dev': '0_1 0_2 0_3 10_1 10_2 10_3 10_4 10_5 16_1'.split(), 'val': '2_1 2_2 2_3 2_4 3_1 3_2 18_1 18_2 18_3'.split()}; os.makedirs(OUT, exist_ok=True); ARMS = ('FA', 'FB')
def go(x):
    a, w = x; it = w.replace('_', '_t'); C = f'{D}/inputs30_root/derived/coda_windows'; g = f'{C}/coda{it}_gt.csv'
    o = f'{OUT}/{a}_{w}.json'; r = subprocess.run(['python3', 'eval/coda_eval.py', '--ignore-undefined', '--ignore-order', 'joint', '--grid', 'scans', '--frames', 'all', '--run', f'{D}/sins_final/dev/free36_aw/coda/{a}/{it}_r1/{a}_v2_coda{it}', '--gt', g, '--odom', f'{C}/coda{it}_odom', '--out', o], capture_output=True, text=True)
    if r.returncode: sys.exit(f'FAILED {x} {r.stderr[-400:]}')
    return x, json.load(open(o))['metrics']
with ThreadPoolExecutor(int(os.environ.get('NP', 6))) as P: R = dict(P.map(go, [(a, w) for W in SETS.values() for w in W for a in ARMS]))
e = lambda m: m['fp'] + m['fn'] + m['idsw']
J = {}
for S, W in SETS.items():
    for v in ('full', 'dynamic_only'):
        T = {a: [sum(R[a, w][v][k] for w in W) for k in ('fp', 'fn', 'idsw', 'num_gt')] for a in ARMS}; E = {w: (e(R['FA', w][v]), e(R['FB', w][v])) for w in W}; s = {a: sum(T[a][:3]) for a in ARMS}
        print(f'{S:6s} {v:12s} errors {s["FA"]} -> {s["FB"]} ({100 * (s["FB"] / s["FA"] - 1):+.1f}%) | MOTA {100 * (1 - s["FA"] / T["FA"][3]):.1f} -> {100 * (1 - s["FB"] / T["FB"][3]):.1f} | fewer in {sum(b < a for a, b in E.values())} of 9 | fp fn idsw gt {T["FA"]} -> {T["FB"]} || ' + ', '.join(f'{w} {a}->{b}' for w, (a, b) in E.items()))
        if v == 'full': J[S] = (s, sum(b < a for a, b in E.values()))
    P = 'potentially_dynamic'
    for a in ARMS: c = [R[a, w]['full']['confusion'] for w in W]; print(f"   PD {S} {a}: on still {sum(x[P][P] for x in c)} of {sum(sum(x[P].values()) for x in c)}, on moving {sum(x['dynamic'][P] for x in c)}, on nobody {sum(R[a, w]['full']['fp_by_state'].get(P, 0) for w in W)}")
(v, n), (d, _) = J['val'], J['dev']; bad = d['FB'] > 1.005 * d['FA']
print('RULE:', 'ADOPTED' if v['FB'] <= v['FA'] - 30 and n >= 6 and not bad else 'REJECTED' if v['FB'] >= v['FA'] or bad else 'OPEN')
