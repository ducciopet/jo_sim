#!/usr/bin/env python3
"""Scores of chain_smallbox36_aw.sh (SB = coda_v22cr, SC = coda_v23sc), 9 dev and 9 unseen windows with the scans at their true instant; rule in the header of the chain.
usage (evaluation container): smallbox36_score.py <~/datasets_SINS/derived> <out dir>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
D, OUT = sys.argv[1:3]; SETS = {'dev': '0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(), 'unseen': '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()}; W = sum(SETS.values(), []); os.makedirs(OUT, exist_ok=True)
def go(a):
    arm, w, v = a; it = w.replace('_w', '_s'); C = f'{D}/scan80_root/derived/coda_windows'; o = f'{OUT}/{v}_{arm}_{w}.json'
    r = subprocess.run(['python3', 'eval/coda_eval.py', '--ignore-undefined', *(['--ignore-order', 'joint'] if v == 'e4' else []), '--frames', 'all', '--run', f'{D}/sins_final/dev/smallbox36_aw/coda/{arm}/{it}_r1/{arm}_v2_coda{it}', '--gt', f'{C}/coda{it}_gt.csv', '--odom', f'{C}/coda{it}_odom', '--out', o], capture_output=True, text=True)
    if r.returncode: print('FAILED', a, r.stderr[-300:]); return a, None
    return a, json.load(open(o))['metrics']
with ThreadPoolExecutor(6) as P: R = dict(P.map(go, [(a, w, v) for v in ('e4', 'e3') for w in W for a in ('SB', 'SC')]))
print('views in the result:', list(next(x for x in R.values() if x)))
for v, (S, W) in ((v, q) for v in ('e4', 'e3') for q in SETS.items()):
    for k in next(x for x in R.values() if x):
        t = {'SB': [0] * 5, 'SC': [0] * 5}; win = 0; L = []
        for w in W:
            e = {}
            for a in ('SB', 'SC'):
                m = R[(a, w, v)][k]; q = [m.get('fp', 0), m.get('fn', 0), m.get('idsw', m.get('id_switches', 0)), m.get('num_gt', 0), m.get('tp', 0)]; t[a] = [x + y for x, y in zip(t[a], q)]; e[a] = sum(q[:3])
            win += e['SC'] < e['SB']; L.append(f'{w} {e["SB"]}->{e["SC"]}')
        s = {a: (sum(t[a][:3]), 100 * (1 - sum(t[a][:3]) / max(1, t[a][3]))) for a in t}
        print(f'{S:6s} {v} {k:16s} errors {s["SB"][0]} -> {s["SC"][0]} | MOTA {s["SB"][1]:.1f} -> {s["SC"][1]:.1f} | fewer in {win} of 9 | fp fn idsw {t["SB"][:3]} -> {t["SC"][:3]} | rows {t["SB"][3]} {t["SC"][3]} || ' + ', '.join(L))
