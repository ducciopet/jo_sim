#!/usr/bin/env python3
"""Scores of chain_cams24_aw.sh (rule in its header, written before any score). BO = both cameras, ZE = front ZED alone, ST = stereo alone; coda_v26io, corrected instants, e4, annotated scans only.
usage (evaluation container): cams24_score.py <absolute path of datasets_SINS/derived> <out dir>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
D, OUT = sys.argv[1:3]; W = '0_1 0_2 0_3 10_1 10_2 10_3 10_4 10_5'.split(); ARMS = ('BO', 'ZE', 'ST'); os.makedirs(OUT, exist_ok=True); C = f'{D}/inputs30_root/derived/coda_windows'
def go(x):
    a, w = x; it = w.replace('_', '_t'); o = f'{OUT}/{a}_{w}.json'
    r = subprocess.run(['python3', 'eval/coda_eval.py', '--ignore-undefined', '--ignore-order', 'joint', '--grid', 'scans', '--frames', 'all', '--run', f'{D}/sins_final/dev/cams24_aw/coda/{a}/{it}_r1/{a}_v2_coda{it}', '--gt', f'{C}/coda{it}_gt.csv', '--odom', f'{C}/coda{it}_odom', '--out', o], capture_output=True, text=True)
    if r.returncode: sys.exit(f'FAILED {x} {r.stderr[-400:]}')
    return x, json.load(open(o))['metrics']
with ThreadPoolExecutor(int(os.environ.get('NP', 6))) as P: R = dict(P.map(go, [(a, w) for w in W for a in ARMS]))
e = lambda m: m['fp'] + m['fn'] + m['idsw']
for v in ('full', 'dynamic_only'):
    E = {a: {w: e(R[a, w][v]) for w in W} for a in ARMS}
    for a in ARMS: q = [sum(R[a, w][v][k] for w in W) for k in ('fp', 'fn', 'idsw', 'num_gt')]; print(f'{v:12s} {a} errors {sum(q[:3])} MOTA {100 * (1 - sum(q[:3]) / q[3]):.1f} | fp fn idsw gt {q} ||', ', '.join(f'{w} {E[a][w]}' for w in W))
    for a in ARMS[1:]:
        B, A = sum(E['BO'].values()), sum(E[a].values()); d = {w: E['BO'][w] - E[a][w] for w in W}; worse = sum(x > 0 for x in d.values()); big = max(d, key=lambda w: abs(d[w])); verdict = 'CONFIRMED' if B >= 1.02 * A and worse >= 6 else 'NOT CONFIRMED' if B <= A else 'OPEN'
        print(f'   both against {a}: {B - A:+d} errors ({100 * (B / A - 1):+.1f}%), both worse in {worse} of 8, without {big}: {B - A - d[big]:+d} -> "two do worse" {verdict}')
