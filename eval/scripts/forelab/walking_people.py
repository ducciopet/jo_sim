#!/usr/bin/env python3
"""Walking people of ForeLab moving (ground truth dynamic): published as D, as PD, or not at all, in and out of view; one-to-one within 1 m, as stops_score.py. usage (evaluation container): walking_people.py <arm>=<run,run> ..."""
import os, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd; from scipy.optimize import linear_sum_assignment; from harness.ros_io import load_obstacles; from harness.tracks import objects
FOV = {(a, b): str(f) == 'True' for a, b, f in pd.read_csv(M['G'], usecols=['t_ns', 'track_id', 'in_fov'])[['t_ns', 'track_id', 'in_fov']].itertuples(index=False)}
def one(x):
    P = objects(load_obstacles(x[1])[0]); P = P[P.state.isin(['dynamic', 'potentially_dynamic'])]; by = dict(tuple(P.groupby('t_ns'))); pt = np.array(sorted(by)); R = []
    for t, g in M['gb'].items():
        n = np.searchsorted(pt, t, 'right') - 1; st = ['none'] * len(g)
        if n >= 0 and t - pt[n] <= .25e9:
            q = by[pt[n]]; D = np.hypot(*(g[['x', 'y']].to_numpy(float)[:, None] - q[['x', 'y']].to_numpy(float)).transpose(2, 0, 1))
            for u, v in zip(*linear_sum_assignment(np.where(D <= 1, D, 1e6))):
                if D[u, v] <= 1: st[u] = q.state.iloc[v]
        R += [(x[0], FOV.get((t, i)), s) for i, gs, s in zip(g.track_id, g.state, st) if gs == 'dynamic']
    return R
if __name__ == '__main__':
    with Pool(6) as P: D = pd.DataFrame(sum(P.map(one, [(a.split('=')[0], r) for a in A for r in a.split('=')[1].split(',')], chunksize=1), []), columns=['arm', 'in_view', 'out'])
    for k in (['arm'], ['arm', 'in_view']): print((D.groupby(k).out.value_counts(normalize=True).unstack() * 100).round(1).join(D.groupby(k).size().rename('n')).to_string())
