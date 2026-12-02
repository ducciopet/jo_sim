#!/usr/bin/env python3
"""Nested published pairs on CODa vs the GT: are the inner and outer box the same annotated object (fragmentation / duplicate),
two different annotated objects (genuine separate agents), one annotated + one not (an agent next to unannotated clutter), or none?
A centre belongs to a GT box if it lies inside the oriented box grown by 0.3 m; GT frame nearest in time within 0.15 s."""
import json, glob, os, math, collections
import numpy as np, pandas as pd
O = os.path.join(os.path.dirname(__file__), 'out'); W = '/mnt/nas-imperatore/datasets_SINS/derived/coda_windows'
def inside(px, py, g, m=0.3):
    c, s = math.cos(g.yaw), math.sin(g.yaw); dx, dy = px - g.x, py - g.y
    return abs(dx*c + dy*s) <= g.l/2 + m and abs(-dx*s + dy*c) <= g.w/2 + m
def name(ds, it): return 'CODa unseen' if ds == 'coda_new' else ('CODa exposed' if it.startswith(('11_', '12_')) else 'CODa dev')
R = collections.defaultdict(lambda: collections.Counter()); RC = collections.defaultdict(lambda: collections.Counter())
for f in sorted(glob.glob(O + '/coda*__*.json')):
    ds, it = os.path.basename(f)[:-5].split('__'); w = f'coda{it}' if '_' in it else f'coda0_{it}'
    gtp = f'{W}/{w}_gt.csv'
    if not os.path.exists(gtp): continue
    gt = pd.read_csv(gtp, keep_default_na=False); gt = gt[gt['track_id'].astype(int) >= 0]
    for c in ('x', 'y', 'yaw', 'l', 'w'): gt[c] = gt[c].astype(float)
    frames = np.sort(gt['t_ns'].astype(np.int64).unique()); byf = {t: g for t, g in gt.groupby(gt['t_ns'].astype(np.int64))}
    for p in json.load(open(f))['pairs']:
        k = int(np.argmin(np.abs(frames - p['stamp'])))
        if abs(int(frames[k]) - p['stamp']) > 0.15e9: continue
        g = byf[frames[k]]
        ids = []
        for xy in (p['in_xy'], p['out_xy']):
            hit = [int(r.track_id) for r in g.itertuples() if inside(xy[0], xy[1], r)]
            ids.append(set(hit))
        a, b = ids
        cat = 'same GT object' if a & b else ('two GT objects' if a and b else ('one annotated' if a or b else 'no GT object'))
        key = name(ds, it); pub = 'D/PD' if (p['in_state'] != 'static' and p['out_state'] != 'static') else 'with S'
        R[key][cat] += 1; R[key]['n'] += 1; RC[(key, pub)][cat] += 1; RC[(key, pub)]['n'] += 1
        if p['iov'] > 0.9: R[key + ' (IoV>0.9)'][cat] += 1; R[key + ' (IoV>0.9)']['n'] += 1
out = {}
for k, c in sorted(list(R.items()) + [(f'{a} / {b}', v) for (a, b), v in RC.items()]):
    n = c['n']; out[k] = {x: round(100*c[x]/n, 1) for x in ('same GT object', 'two GT objects', 'one annotated', 'no GT object')}; out[k]['pairs'] = n
    print(f"{k:28s} n={n:6d}  " + '  '.join(f'{x} {out[k][x]:5.1f}%' for x in ('same GT object', 'two GT objects', 'one annotated', 'no GT object')))
json.dump(out, open(os.path.join(os.path.dirname(__file__), 'gt_match.json'), 'w'), indent=1)
