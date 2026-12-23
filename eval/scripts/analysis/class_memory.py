#!/usr/bin/env python3
"""How many YOLO votes stand behind the class that a still track keeps when YOLO no longer sees it: agents vs false (23/12), on recorded runs.
MEMORY row = published potentially_dynamic row whose last vote is > 1.6 s old (inside the view the class is cleared after at most 15 ticks). True = within 0.5 m of an annotated
agent of any class, false = > 1 m from all, within 20 m. usage (evaluation container): class_memory.py <runs dir with V10/ V11/> <out csv>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); D, OUT = sys.argv[1:3]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from first_vote import Ann, W
from vehicle_box_live2 import read
from harness.ros_io import load_odometry, stamp_ns
def one(q):
    a, w, k = q; c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); od = load_odometry(c.odom); z = C.odom_ground_z(c.odom); an = Ann(c); run = f"{D}/{a}/{w}_r{k}/{a if k == 1 else f'{a}r{k}'}_v2_coda{w if '_' in w else '0_' + w}"
    H = {(stamp_ns(m.header), o.track_id): o.track_age for m in read(run, '/perception/tracked_dynamic_obstacles') for o in m.obstacles}; R = []; last = {}; dyn = set()
    for m in read(run, '/sins/tracker/tracks'):
        t = stamp_ns(m.header)
        for d in m.detections:
            i = int(d.id.split('_')[-1]); s = d.results[0].hypothesis.class_id
            if s == 'dynamic': dyn.add(i)
            if len(d.results) < 2 or (t, i) not in H: continue
            h = H[(t, i)]; n = int(round(d.results[1].hypothesis.score * max(h, 1))); o = last.get(i)
            if o is None or n > o[0] or d.results[1].hypothesis.class_id != o[2]: last[i] = o = (n, t, d.results[1].hypothesis.class_id)
            if s != 'potentially_dynamic': continue
            p = d.bbox.center.position; R.append(dict(t_ns=t, track_id=i, x=p.x, y=p.y, z=p.z, cls=o[2], votes=n, hits=h, since=(t - o[1]) / 1e9, moved=i in dyn, size=max(d.bbox.size.x, d.bbox.size.y), h=d.bbox.size.z))
    if not R: return pd.DataFrame()
    R = pd.DataFrame(R); rd = C.robot_dist(R, od); R = R[(rd <= 20) & (rd >= 1.2) & (R.z - np.interp(R.t_ns / 1e9, z[:, 0], z[:, 1]) <= 2.5)].copy(); n = [an.near(*r) for r in R[['t_ns', 'x', 'y']].itertuples(index=False)]; R['d'] = [np.nan if m is None else m[0] for m in n]; R['near'] = ['' if m is None else m[1] for m in n]; return R.assign(arm=a, w=w, k=k)
if __name__ == '__main__':
    pd.set_option('display.width', 200)
    with Pool(12) as P: A = pd.concat(P.map(one, [(a, w, k) for w in W for a in ('V10', 'V11') for k in (1, 2, 3)], chunksize=1))
    A = A[A.d.notna()]; A['truth'] = np.where(A.d <= .5, 'agent', np.where(A.d > 1, 'false', 'edge')); A['mem'] = A.since > 1.6; A.to_csv(OUT, index=False, float_format='%.3f'); b = [0, 1, 2, 3, 5, 10, 20, 50, 1e9]; lab = ['1', '2', '3', '4-5', '6-10', '11-20', '21-50', '>50']
    A['v'] = pd.cut(A.votes.clip(lower=1), b, labels=lab); A['frac'] = pd.cut(A.votes / A.hits.clip(lower=1), [-1, .02, .05, .1, .2, .5, 2]); A['key'] = A.arm + A.k.astype(str) + A.w + '#' + A.track_id.astype(str)
    print(A.groupby(['mem', 'truth']).agg(rows=('d', 'size'), tracks=('key', 'nunique')).to_string())
    for m, g in (('memory, never dynamic', A[A.mem & ~A.moved]), ('memory, was dynamic', A[A.mem & A.moved]), ('fresh vote', A[~A.mem])):
        for q in ('v', 'frac'): print(f'\n== {m}: rows (tracks) by {q}'); x = g.pivot_table(index=q, columns='truth', values='key', aggfunc=['size', 'nunique'], observed=False).fillna(0).astype(int); print(x.to_string())
    g = A[A.mem & ~A.moved & (A.votes <= 3) & (A.truth == 'agent')]; print('\nagents kept in memory on <= 3 votes'); print(g.groupby(['w', 'near', 'cls']).agg(rows=('d', 'size'), tracks=('key', 'nunique')).to_string())
    A = A.reset_index(drop=True).sort_values(['key', 't_ns']); veh = A.cls.isin(['car', 'truck', 'bus']); A['smax'] = A.groupby('key')['size'].cummax(); print('\nvehicle class: rows (tracks) by the largest length seen so far [m], agents that ARE vehicles vs false'); g = A[veh & ((A.truth == 'false') | ((A.truth == 'agent') & (A.near == 'vehicle')))].copy(); g['mt'] = np.where(g.mem, 'memory ', 'fresh ') + g.truth; g['len'] = pd.cut(g.smax, [0, .5, .8, 1, 1.5, 2, 3, 99]); print(g.pivot_table(index='len', columns='mt', values='key', aggfunc=['size', 'nunique'], observed=False).fillna(0).astype(int).to_string())
    g = A[(A.cls == 'person') & ((A.truth == 'false') | ((A.truth == 'agent') & (A.near == 'person')))].copy(); g['mt'] = np.where(g.mem, 'memory ', 'fresh ') + g.truth; g['height'] = pd.cut(g.h, [0, .5, 1, 1.5, 1.9, 2.2, 2.5, 9]); print('\nperson class: rows (tracks) by height [m]'); print(g.pivot_table(index='height', columns='mt', values='key', aggfunc=['size', 'nunique'], observed=False).fillna(0).astype(int).to_string())
    for n, m in (('vehicle, length so far < 1 m', veh & (A.smax < 1)), ('person taller than 2.2 m', (A.cls == 'person') & (A.h > 2.2))): print(f'\n{n}, by window'); print(A[m].groupby(['w', 'truth', 'near']).agg(rows=('d', 'size'), tracks=('key', 'nunique')).to_string())
