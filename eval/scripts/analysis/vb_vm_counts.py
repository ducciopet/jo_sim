#!/usr/bin/env python3
"""VB / VM counts (laptop request 15/12): pooled e3 FP / FN / IDSW (metrics.full) per arm and rep over CODa dev 9 windows, and per-window
IDSW on 10_w4 and 10_w1. Selected run per <w>_r<k>/selected.json, as rq_cmp.py.
usage: NO=<nas coda dir> RES=<results coda dir> vb_vm_counts.py G0 FM AP SA"""
import json, os, sys
from pathlib import Path
N, R = Path(os.environ['NO']), Path(os.environ['RES'])
WS = ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']
def js(a, w, k):
    s = N / a / f'{w}_r{k}' / 'selected.json'; rr = s.exists() and json.load(open(s)).get('use', 'orig') == 'rerun'
    t = a if k == 1 else f'{a}r{k}'
    return json.load(open(R / a / 'e3' / f'{t}_{w}{"_rerun" if rr else ""}.json'))['metrics']['full']
out = {}
for a in sys.argv[1:]:
    for k in [int(x) for x in os.environ.get('REPS', '1 2 3').split()]:
        M = {w: js(a, w, k) for w in WS}; s = {x: sum(m[x] for m in M.values()) for x in ('fp', 'fn', 'idsw', 'num_gt')}
        mota = 100 * (1 - (s['fp'] + s['fn'] + s['idsw']) / s['num_gt'])
        out[f'{a}_r{k}'] = dict(s, mota=mota, idsw_10_w4=M['10_w4']['idsw'], idsw_10_w1=M['10_w1']['idsw'])
        print(f"{a} r{k}: FP {s['fp']:5d} FN {s['fn']:5d} IDSW {s['idsw']:4d} MOTA {mota:5.1f} | IDSW 10_w4 {M['10_w4']['idsw']:3d} 10_w1 {M['10_w1']['idsw']:3d}")
json.dump(out, open(R.parent / os.environ.get('COUNTS', 'counts.json'), 'w'), indent=1)
