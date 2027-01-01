#!/usr/bin/env python3
"""Published boxes farther than 1 m from every annotated person (dynamic and PD apart), ForeLab moving or JRDB bytes, sampled at the ground truth instants as stops_score.py. usage (evaluation container): nobody_boxes.py <arm>=<run,run> ..."""
import os, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np; from harness.ros_io import load_obstacles
def one(x):
    P = load_obstacles(x[1])[0]; P = P[P.state.isin(['dynamic', 'potentially_dynamic'])]; by = dict(tuple(P.groupby('t_ns'))); pt = np.array(sorted(by)); n = dict(dynamic=0, potentially_dynamic=0)
    for t in M['frames']:
        k = np.searchsorted(pt, t, 'right') - 1
        if k < 0 or t - pt[k] > .25e9: continue
        q = by[pt[k]]; f = np.hypot(*(M['allp'][t][:, None] - q[['x', 'y']].to_numpy(float)).transpose(2, 0, 1)).min(0) > 1
        for s in n: n[s] += int((f & (q.state == s).to_numpy()).sum())
    return x[0], n
if __name__ == '__main__':
    with Pool(4) as P: Z = P.map(one, [(a.split('=')[0], r) for a in A for r in a.split('=')[1].split(',')], chunksize=1)
    for a in dict.fromkeys(z[0] for z in Z):
        for s in ('dynamic', 'potentially_dynamic'): v = [z[1][s] for z in Z if z[0] == a]; print(f'{a:5s} {s:20s} on nobody {v} sum {sum(v)}')
