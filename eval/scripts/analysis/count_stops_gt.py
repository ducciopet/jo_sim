#!/usr/bin/env python3
"""How many real stops does a labelled sequence hold? Ground truth only, no tracker output is read.
A stop: a person whose 1 s centred speed was >= 0.5 m/s for >= 1 s within the 2 s before, then <= --still (0.3 m/s, the paper's GT rule) for >= 2 s, net shift <= 0.4 m, within --range at the stop, >= 1 LiDAR point at some time in the stop.
Also: stops longer than 5 s, stops after which the person leaves again, stops with npts = 0 for >= 0.5 s (npts0: hidden OR JRDB no_eval, which jrdb_to_bag.py also writes as npts 0; NOT a count of occlusions).
usage: count_stops_gt.py [--range 15] [--still 0.3] <gt.csv> ..."""
import argparse; from pathlib import Path; import numpy as np, pandas as pd
a = argparse.ArgumentParser(); a.add_argument('gt', nargs='+'); a.add_argument('--range', type=float, default=15.); a.add_argument('--still', type=float, default=.3); a = a.parse_args(); R = []
for f in a.gt:
    g = pd.read_csv(f, keep_default_na=False); g = g[(g.x != '') & g['class'].str.lower().isin(['pedestrian', 'person'])]; n = dict(people=g.track_id.nunique(), still_s=0., stops=0, over5=0, leaves=0, npts0=0, agents=set())
    for i, q in g.groupby('track_id'):
        q = q.sort_values('t_ns'); t = q.t_ns.to_numpy(float) / 1e9
        if t[-1] - t[0] < 4: continue
        u = np.arange(t[0], t[-1], .1); x, y = (np.interp(u, t, q[k].to_numpy(float)) for k in 'xy'); r = np.interp(u, t, q.range.to_numpy(float)); pts = np.interp(u, t, pd.to_numeric(q.npts, errors='coerce').fillna(0).to_numpy(float))
        gap = np.interp(u, t, np.r_[np.diff(t), 0]) > 1.; lo, hi = np.clip(np.arange(len(u)) - 5, 0, None), np.clip(np.arange(len(u)) + 5, None, len(u) - 1); v = np.hypot(x[hi] - x[lo], y[hi] - y[lo]) / np.maximum(u[hi] - u[lo], .1); st = (v <= a.still) & ~gap; n['still_s'] += .1 * (st & (r <= a.range)).sum(); k = 0
        while k < len(u):
            if not st[k]: k += 1; continue
            e = k
            while e + 1 < len(u) and st[e + 1]: e += 1
            if e - k >= 20 and (v[max(0, k - 20):k] >= .5).sum() >= 10 and r[k] <= a.range and pts[k:e + 1].max() >= 1 and np.hypot(x[e] - x[k], y[e] - y[k]) <= .4:
                h = pts[k:e + 1] < 1; n['stops'] += 1; n['over5'] += e - k >= 50; n['leaves'] += bool((v[e:e + 30] >= .5).sum() >= 10); n['npts0'] += bool(np.convolve(h, np.ones(5), 'valid').max() >= 5); n['agents'].add(i)
            k = e + 1
    n['agents'] = len(n['agents']); n['duration_s'] = (g.t_ns.max() - g.t_ns.min()) / 1e9; R.append(dict(seq=Path(f).stem, **n))
T = pd.DataFrame(R).set_index('seq').round(0).astype(int); T.loc['TOTAL'] = T.sum(); print(T.to_string())
