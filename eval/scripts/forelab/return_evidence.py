#!/usr/bin/env python3
"""What tells a person who comes back from a thing taken by their track, ForeLab moving, tracker log + recorded object boxes. Returns (absence > 0.25 s) of confirmed tracks with class person that were on an annotated person when last seen.
Per return: gap, jump, size against the track's own median of its last 1 s before; 'stood' = scans of the last 2 s before the absence with an object box within 0.3 m of the returned box while the track's own box was > 0.5 m from there (the thing was already there while the person was elsewhere).
Weight = PD rows on nobody (> 1 m) of the stay that follows; rows = its PD rows on a person (< 0.5 m).
usage (evaluation container): return_evidence.py <out.csv> <run name>=<csv> ..."""
import os, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); O, *A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd
import rosbag2_py; from rclpy.serialization import deserialize_message; from vision_msgs.msg import Detection3DArray
def boxes(r):
    b = rosbag2_py.SequentialReader(); b.open(rosbag2_py.StorageOptions(uri=str(J / 'bags/forelab_loq/runs' / r), storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr')); T = '/sins/dbscan_detector/fused/detections3d'; b.set_filter(rosbag2_py.StorageFilter(topics=[T])); D = {}
    while b.has_next():
        m = deserialize_message(b.read_next()[1], Detection3DArray); D[round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 3)] = np.array([(d.bbox.center.position.x, d.bbox.center.position.y) for d in m.detections]).reshape(-1, 2)
    return D
def one(z):
    r, p = z; B = boxes(r); bt = np.array(sorted(B)); L = pd.read_csv(p, on_bad_lines='skip', low_memory=False, usecols='t id ox oy x y confirmed matched speed cls status fov sx sy sz'.split()); L = L[L.matched == 1].sort_values(['id', 't'], kind='stable'); f = M['frames'] / 1e9
    def dist(t, x, y):
        k = np.abs(f - t).argmin(); return np.hypot(*(M['allp'][M['frames'][k]] - (x, y)).T).min() if abs(f[k] - t) < .06 else np.nan
    out = []
    for i, g in L.groupby('id'):
        t = g.t.values; c = np.flatnonzero(np.diff(t) > .25) + 1; e = np.r_[c[1:], len(g)]
        for a, b in zip(c, e):
            q, w = g.iloc[a], g.iloc[:a]; w = w[w.t > w.t.iloc[-1] - 1]; l = w.iloc[-1]
            if q.confirmed != 1 or l.cls != 'person' or not dist(l.t, l.ox, l.oy) < .5: continue
            n = dist(q.t, q.ox, q.oy); s = g.iloc[a:b]; s = s[s.status.astype(str).str.startswith('potentia')]; ds = np.array([dist(*v) for v in s[['t', 'x', 'y']].values]); h = g.iloc[:a]; h = h[h.t > l.t - 2]; st = el = 0
            for tt, x, y in h[['t', 'ox', 'oy']].values:
                if np.hypot(x - q.ox, y - q.oy) <= .5: continue
                j = np.abs(bt - tt).argmin(); el += 1; d = B[bt[j]]; st += len(d) > 0 and abs(bt[j] - tt) < .02 and np.hypot(*(d - (q.ox, q.oy)).T).min() < .3
            out.append((r[:6], i, q.t - f[0], 'person' if n < .5 else 'nobody' if n > 1 else '0.5-1 m' if n == n else 'not annotated', q.t - l.t, np.hypot(q.ox - l.ox, q.oy - l.oy), l.speed, q.fov, q.sz / w.sz.median(), q.sx * q.sy / (w.sx * w.sy).median(), q.sz, w.sz.median(), max(q.sx, q.sy), st, el, int((ds > 1).sum()), int((ds < .5).sum()), b - a))
    return pd.DataFrame(out, columns='run id t now gap jump v0 fov hr ar h h0 long stood elsewhere bad good n'.split())
if __name__ == '__main__':
    with Pool(6) as P: D = pd.concat(P.map(one, [a.split('=') for a in A], chunksize=1))
    D.to_csv(O, index=False); pd.set_option('display.width', 220); print(D.groupby('now').agg(returns=('t', 'size'), bad=('bad', 'sum'), good=('good', 'sum'), **{f'{k}_{int(p*100)}': (k, lambda v, p=p: v.quantile(p)) for k in ('gap', 'jump', 'hr', 'ar') for p in (.1, .5, .9)}).round(2).T.to_string())
    E = D[D.elsewhere >= 5]; D['stoodthere'] = np.where(D.elsewhere < 5, 'not testable', np.where(D.stood >= .5 * D.elsewhere, 'stood there', 'not there')); print(D.groupby(['stoodthere', 'now'])[['bad', 'good']].agg(['size', 'sum']).to_string())
    D['hcls'] = pd.cut(D.hr, [0, .5, .7, .85, 1.15, 1.5, 99]); print(D.groupby(['hcls', 'now'], observed=True)[['bad', 'good']].agg(['size', 'sum']).to_string())
