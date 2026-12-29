#!/usr/bin/env python3
"""Scores of chain_scantime31_aw.sh: each run against the annotations of its own window (OW = original, NW = scans, poses and annotations at the true instant).
usage (evaluation container): scantime31_score.py <~/datasets_SINS/derived> <out dir>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
D, OUT = sys.argv[1:3]; W = '0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); os.makedirs(OUT, exist_ok=True)
def go(a):
    arm, w, v = a; it = w if arm == 'OW' else w.replace('_w', '_s'); C = f'{D}/coda_windows' if arm == 'OW' else f'{D}/scan80_root/derived/coda_windows'; o = f'{OUT}/{v}_{arm}_{w}.json'
    r = subprocess.run(['python3', 'eval/coda_eval.py', '--ignore-undefined', *(['--ignore-order', 'joint'] if v == 'e4' else []), '--frames', 'all', '--run', f'{D}/sins_final/dev/scantime31_aw/coda/{arm}/{it}_r1/{arm}_v2_coda{it}', '--gt', f'{C}/coda{it}_gt.csv', '--odom', f'{C}/coda{it}_odom', '--out', o], capture_output=True, text=True)
    if r.returncode: print('FAILED', a, r.stderr[-300:]); return a, None
    return a, json.load(open(o))['metrics']
with ThreadPoolExecutor(6) as P: R = dict(P.map(go, [(a, w, v) for v in ('e4', 'e3') for w in W for a in ('OW', 'NW')]))
print('views in the result:', list(next(x for x in R.values() if x)))
for v in ('e4', 'e3'):
    for k in next(x for x in R.values() if x):
        t = {'OW': [0] * 5, 'NW': [0] * 5}; win = 0; L = []
        for w in W:
            e = {}
            for a in ('OW', 'NW'):
                m = R[(a, w, v)][k]; q = [m.get('fp', 0), m.get('fn', 0), m.get('idsw', m.get('id_switches', 0)), m.get('num_gt', 0), m.get('tp', 0)]; t[a] = [x + y for x, y in zip(t[a], q)]; e[a] = sum(q[:3])
            win += e['NW'] < e['OW']; L.append(f'{w} {e["OW"]}->{e["NW"]}')
        s = {a: (sum(t[a][:3]), 100 * (1 - sum(t[a][:3]) / max(1, t[a][3]))) for a in t}
        print(f'{v} {k:16s} errors {s["OW"][0]} -> {s["NW"][0]} | MOTA {s["OW"][1]:.1f} -> {s["NW"][1]:.1f} | fewer in {win} of 9 | fp fn idsw {t["OW"][:3]} -> {t["NW"][:3]} | rows {t["OW"][3]} {t["NW"][3]} || ' + ', '.join(L))
