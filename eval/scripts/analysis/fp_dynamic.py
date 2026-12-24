#!/usr/bin/env python3
"""False DYNAMIC boxes with no annotated agent within 1 m (23/12), from the rows of fp_sites.py, per track: does it really travel, how big, in the camera view, near an agent,
was the same place outside the annotations (an agent annotated there shortly before or after)? usage (evaluation container): fp_dynamic.py <rows.csv.gz>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); IN = sys.argv[1]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np, pandas as pd
from harness.ros_io import load_odometry
from first_vote import Ann
pd.set_option('display.width', 240); pd.set_option('display.max_rows', 300)
A = pd.read_csv(IN, keep_default_na=False, na_values={'d': ['']}); A = A[(A.kind == 'on nothing') & (A.state == 'dynamic')].copy(); O = []
for w, g in A.groupby('w'):
    c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); od = np.asarray(load_odometry(c.odom)); an = Ann(c); rx, ry = np.interp(g.t, od[:, 0], od[:, 1]), np.interp(g.t, od[:, 0], od[:, 2]); ya = np.interp(g.t, od[:, 0], np.unwrap(od[:, 3])); b = (np.degrees(np.arctan2(g.y - ry, g.x - rx) - ya) + 180) % 360 - 180
    gt = pd.read_csv(c.gt, keep_default_na=False); gt = gt[gt.track_id.astype(str) != str(-1)]; T = gt.t_ns.to_numpy(float) / 1e9; G = gt[['x', 'y']].astype(float).to_numpy(); n = []
    for t, x, y in zip(g.t, g.x, g.y):
        q = (np.abs(T - t) < 2) & (np.hypot(G[:, 0] - x, G[:, 1] - y) < 1.0); n.append(q.any())
    O.append(g.assign(rng=np.hypot(g.x - rx, g.y - ry), brg=b, trail=n))
A = pd.concat(O); A['size'] = A[['l', 'wd']].max(axis=1)
print('rows', len(A), 'per run', len(A) / 6); 
for n, x in (('window', A.w), ('class', A.cls.replace('', '-')), ('range m', pd.cut(A.rng, [0, 5, 10, 15, 20])), ('|bearing| deg', pd.cut(A.brg.abs(), [0, 40, 90, 135, 180])), ('longest side m', pd.cut(A['size'], [0, .3, .6, 1, 1.5, 3, 20])), ('height m', pd.cut(A.h, [0, .5, 1, 1.5, 2, 2.5, 5])), ('speed m/s', pd.cut(A.v, [-1, .2, .35, .7, 1.2, 2, 20])), ('distance from closest agent m', pd.cut(A.d, [1, 1.5, 2, 3, 5, 10, 200])), ('an agent annotated there within 2 s', A.trail)): print(f'\nby {n}:', {str(k): int(v) for k, v in x.value_counts(sort=False).sort_index().items() if v})
K = A.sort_values('t').groupby(['w', 'run', 'id']).agg(n=('t', 'size'), t0=('t', 'min'), dur=('t', lambda s: s.max() - s.min()), x=('x', 'median'), y=('y', 'median'), net=('x', 'size'), v=('v', 'median'), size=('size', 'median'), h=('h', 'median'), cls=('cls', lambda s: s.value_counts().index[0]), d=('d', 'median'), rng=('rng', 'median'), brg=('brg', 'median'), trail=('trail', 'mean'))
q = A.sort_values('t').groupby(['w', 'run', 'id']); K['net'] = np.hypot(q.x.last() - q.x.first(), q.y.last() - q.y.first()); K['ratio'] = K.net / (K.v * K.dur).clip(lower=.05)
print('\ntracks', len(K)); K['kind'] = np.where(K.net < .5, 'stays (<0.5 m)', np.where(K.ratio > .6, 'travels', 'wanders')); print(K.groupby('kind').agg(tracks=('n', 'size'), rows=('n', 'sum'), v=('v', 'median'), size=('size', 'median'), dur=('dur', 'median')).round(2).to_string())
print('\nlongest'); print(K.assign(t0=K.t0 - K.index.get_level_values(0).map(A.groupby('w').t.min())).sort_values('n', ascending=False).head(45).round(2).to_string())
