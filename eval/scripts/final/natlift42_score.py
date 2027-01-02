#!/usr/bin/env python3
"""CODa scores of chain_natlift42_aw.sh (rule in its header, written before any run). NA = coda_v26io, NB = coda_v28nl = the same + track_disocclusion_natural_lift. Windows with corrected instants, e4, annotated scans only.
usage (evaluation container): natlift42_score.py <~/datasets_SINS/derived> <out dir>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
D, OUT = sys.argv[1:3]; SETS = {'dev': '0_t1 0_t2 0_t3 10_t1 10_t2 10_t3 10_t4 10_t5 16_t1'.split(), '2/3/18': '2_t1 2_t2 2_t3 2_t4 3_t1 3_t2 18_t1 18_t2 18_t3'.split()}; ARMS = ('NA', 'NB'); os.makedirs(OUT, exist_ok=True); C = f'{D}/inputs30_root/derived/coda_windows'
def go(x):
    a, w = x; g = f'{D}/inputs30_root/derived/coda_windows_fov/coda{w}_gt.csv'; g = g if os.path.exists(g) else f'{C}/coda{w}_gt.csv'; o = f'{OUT}/{a}_{w}.json'
    r = subprocess.run(['python3', 'eval/coda_eval.py', '--ignore-undefined', '--ignore-order', 'joint', '--grid', 'scans', '--frames', 'all', '--run', f'{D}/sins_final/dev/natlift42_aw/coda/{a}/{w}_r1/{a}_v2_coda{w}', '--gt', g, '--odom', f'{C}/coda{w}_odom', '--out', o], capture_output=True, text=True)
    if r.returncode: sys.exit(f'FAILED {x} {r.stderr[-400:]}')
    return x, json.load(open(o))['metrics']
with ThreadPoolExecutor(8) as P: R = dict(P.map(go, [(a, w) for W in SETS.values() for w in W for a in ARMS]))
e = lambda m: m['fp'] + m['fn'] + m['idsw']
for S, W in {**SETS, 'all 18': sum(SETS.values(), [])}.items():
    for v in ('full', 'dynamic_only'):
        T = {a: [sum(R[a, w][v][k] for w in W) for k in ('fp', 'fn', 'idsw', 'num_gt')] for a in ARMS}; s = {a: sum(T[a][:3]) for a in ARMS}; E = {w: e(R['NB', w][v]) - e(R['NA', w][v]) for w in W}
        print(f'{S:6s} {v:12s} errors {s["NA"]} -> {s["NB"]} ({100 * (s["NB"] / s["NA"] - 1):+.2f}%, limit +0.5) | MOTA {100 * (1 - s["NA"] / T["NA"][3]):.2f} -> {100 * (1 - s["NB"] / T["NB"][3]):.2f} | fp fn idsw {T["NA"][:3]} -> {T["NB"][:3]} |', {w: x for w, x in E.items() if x})
