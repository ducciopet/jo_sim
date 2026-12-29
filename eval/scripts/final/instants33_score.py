#!/usr/bin/env python3
"""Scores of the CODa part of chain_instants33_aw.sh (PB = coda_v19pb, CL = coda_v21cl), both on the windows with scans, poses and annotations at the true instant.
usage (evaluation container): instants33_score.py <~/datasets_SINS/derived> <out dir>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
D, OUT = sys.argv[1:3]; W = '0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); os.makedirs(OUT, exist_ok=True)
def go(a):
    arm, w, v = a; it = w.replace('_w', '_s'); C = f'{D}/scan80_root/derived/coda_windows'; o = f'{OUT}/{v}_{arm}_{w}.json'
    r = subprocess.run(['python3', 'eval/coda_eval.py', '--ignore-undefined', *(['--ignore-order', 'joint'] if v == 'e4' else []), '--frames', 'all', '--run', f'{D}/sins_final/dev/instants33_aw/coda/{arm}/{it}_r1/{arm}_v2_coda{it}', '--gt', f'{C}/coda{it}_gt.csv', '--odom', f'{C}/coda{it}_odom', '--out', o], capture_output=True, text=True)
    if r.returncode: print('FAILED', a, r.stderr[-300:]); return a, None
    return a, json.load(open(o))['metrics']
with ThreadPoolExecutor(6) as P: R = dict(P.map(go, [(a, w, v) for v in ('e4', 'e3') for w in W for a in ('PB', 'CL')]))
print('views in the result:', list(next(x for x in R.values() if x)))
for v in ('e4', 'e3'):
    for k in next(x for x in R.values() if x):
        t = {'PB': [0] * 5, 'CL': [0] * 5}; win = 0; L = []
        for w in W:
            e = {}
            for a in ('PB', 'CL'):
                m = R[(a, w, v)][k]; q = [m.get('fp', 0), m.get('fn', 0), m.get('idsw', m.get('id_switches', 0)), m.get('num_gt', 0), m.get('tp', 0)]; t[a] = [x + y for x, y in zip(t[a], q)]; e[a] = sum(q[:3])
            win += e['CL'] < e['PB']; L.append(f'{w} {e["PB"]}->{e["CL"]}')
        s = {a: (sum(t[a][:3]), 100 * (1 - sum(t[a][:3]) / max(1, t[a][3]))) for a in t}
        print(f'{v} {k:16s} errors {s["PB"][0]} -> {s["CL"][0]} | MOTA {s["PB"][1]:.1f} -> {s["CL"][1]:.1f} | fewer in {win} of 9 | fp fn idsw {t["PB"][:3]} -> {t["CL"][:3]} | rows {t["PB"][3]} {t["CL"][3]} || ' + ', '.join(L))
