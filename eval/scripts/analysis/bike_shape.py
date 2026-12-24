#!/usr/bin/env python3
"""Still objects published with a two-wheeler class: annotated bikes / scooters vs fixed objects (24/12), recorded runs, no new run. Height, top above the ground (robot's base height),
length, votes. true = within 0.5 m of an annotated two-wheeler, agent = of another agent, false = > 1 m from all; within 20 m. usage (evaluation container): bike_shape.py <runs dir with V10/ V11/> <out csv.gz>"""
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
    H = {(stamp_ns(m.header), o.track_id): o.track_age for m in read(run, '/perception/tracked_dynamic_obstacles') for o in m.obstacles}; R = []; last = {}
    for m in read(run, '/sins/tracker/tracks'):
        t = stamp_ns(m.header)
        for d in m.detections:
            i = int(d.id.split('_')[-1])
            if len(d.results) < 2 or (t, i) not in H: continue
            h = H[(t, i)]; cl = d.results[1].hypothesis.class_id; n = int(round(d.results[1].hypothesis.score * max(h, 1))); o = last.get(i)
            if o is None or n > o[0] or cl != o[2]: last[i] = o = (n, t, cl)
            if cl not in ('bicycle', 'motorcycle', 'motorbike') or d.results[0].hypothesis.class_id != 'potentially_dynamic': continue
            p, s = d.bbox.center.position, d.bbox.size; R.append(dict(t_ns=t, track_id=i, x=p.x, y=p.y, z=p.z, l=max(s.x, s.y), wd=min(s.x, s.y), h=s.z, cls=cl, votes=n, hits=h, since=(t - o[1]) / 1e9))
    if not R: return pd.DataFrame()
    R = pd.DataFrame(R); rd = C.robot_dist(R, od); R['rng'] = rd; R['top'] = R.z + R.h / 2 - np.interp(R.t_ns / 1e9, z[:, 0], z[:, 1]); R = R[(rd <= 20) & (rd >= 1.2)].copy(); n = [an.near(*r) for r in R[['t_ns', 'x', 'y']].itertuples(index=False)]
    R['d'] = [np.nan if m is None else m[0] for m in n]; R['near'] = ['' if m is None else m[1] for m in n]; R['obj'] = ['' if m is None else str(m[2]) for m in n]; R['fov'] = [m is not None and m[3] for m in n]; return R.assign(arm=a, w=w, k=k, tt=(R.t_ns - R.t_ns.min()) / 1e9)
if __name__ == '__main__':
    pd.set_option('display.width', 200); pd.set_option('display.max_rows', 200)
    with Pool(12) as P: A = pd.concat(P.map(one, [(a, w, k) for w in W for a in ('V10', 'V11') for k in (1, 2, 3)], chunksize=1))
    A = A[A.d.notna()]; A['truth'] = np.where(A.d <= .5, np.where(A.near == 'bike', 'true', 'agent'), np.where(A.d > 1, 'false', 'edge')); A['key'] = A.arm + A.k.astype(str) + A.w + '#' + A.track_id.astype(str); A.to_csv(OUT, index=False, float_format='%.3f'); A = A[A.truth != 'edge']
    print(A.groupby('truth').agg(rows=('d', 'size'), tracks=('key', 'nunique'), places=('obj', 'nunique'), h=('h', 'median'), top=('top', 'median'), l=('l', 'median'), wd=('wd', 'median'), votes=('votes', 'median'), since=('since', 'median')).round(2).to_string()); A = A.reset_index(drop=True); A['lmax'] = A.sort_values('t_ns').groupby('key').l.cummax(); A['topmin'] = A.sort_values('t_ns').groupby('key').top.cummin()
    for c, b in (('h', [0, .3, .6, .9, 1.2, 1.4, 1.6, 1.8, 2, 9]), ('top', [-9, .3, .6, .9, 1.2, 1.4, 1.6, 1.8, 2, 2.5, 9]), ('topmin', [-9, .6, .9, 1.2, 1.4, 1.6, 1.8, 2, 2.5, 9]), ('lmax', [0, .5, .8, 1, 1.2, 1.5, 2, 9]), ('votes', [-1, 1, 2, 3, 5, 10, 20, 1e9])):
        print(f'\n{c}: rows / tracks'); print(A.assign(b=pd.cut(A[c], b)).pivot_table(index='b', columns='truth', values='key', aggfunc=['size', 'nunique'], observed=False, fill_value=0).to_string())
    g = A[(A.truth == 'true') & (A.top > 1.5)]; print('\ntrue two-wheelers with the top above 1.5 m'); print(g.groupby(['w', 'obj']).agg(rows=('d', 'size'), runs=('key', 'nunique'), h=('h', 'median'), top=('top', 'median'), l=('l', 'median')).round(2).to_string())
