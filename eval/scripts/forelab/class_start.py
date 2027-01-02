#!/usr/bin/env python3
"""How the class person begins on a track that is never on a person and is then published PD on nobody (> 1 m from every annotated person). ForeLab moving, tracker log + the recorded detections of the same run.
Route at the instant the class appears: 'leaf' = the detection itself carries the class (camera points matched to the object by dbscan_detector_node), 'projection' = LiDAR-only detection without a class (its box projected on the YOLO box), 'other' = camera-covered detection without a class (class anchor, handover).
Beside it: has the nearest annotated person an own detection (< 0.5 m), with the class or not. Good starts (track within 0.5 m of a person at that instant) as comparison.
usage (evaluation container): class_start.py <log csv>=<run bag> ..."""
import os, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd
import rosbag2_py; from rclpy.serialization import deserialize_message; from vision_msgs.msg import Detection3DArray
def dets(bag):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', '')); T = '/sins/dbscan_detector/fused/detections3d'; r.set_filter(rosbag2_py.StorageFilter(topics=[T])); D = {}
    while r.has_next():
        m = deserialize_message(r.read_next()[1], Detection3DArray); D[round(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, 3)] = [(d.bbox.center.position.x, d.bbox.center.position.y, d.bbox.size.x, d.bbox.size.y, d.bbox.size.z, d.results[0].hypothesis.class_id if d.results else '', d.results[1].hypothesis.class_id if len(d.results) > 1 else '') for d in m.detections]
    return D
def one(z):
    p, bag = z.split('='); L = pd.read_csv(p, on_bad_lines='skip', low_memory=False, usecols='t id ox oy x y confirmed matched hits cls status fov sx sy sz'.split()); L = L[L.matched == 1].sort_values(['id', 't'], kind='stable'); f = M['frames'] / 1e9
    k = np.clip(np.searchsorted(f, L.t), 1, len(f) - 1); k = np.where(abs(f[k] - L.t) < abs(f[k - 1] - L.t), k, k - 1); ok = abs(f[k] - L.t.values) < .06; L['k'] = np.where(ok, k, -1)
    L['d'] = [np.hypot(*(M['allp'][M['frames'][j]] - (u, v)).T).min() if j >= 0 else np.nan for j, u, v in zip(L.k, L.x, L.y)]; L['c'] = L.cls.fillna('-').astype(str) == 'person'; g = L.groupby('id'); L['ever'] = (L.d < .5).astype(int).groupby(L.id).cummax()
    s = L.c & ~g.c.shift(fill_value=False); L['start'] = s.groupby(L.id).cumsum(); L['bad'] = (L.confirmed == 1) & L.status.astype(str).str.startswith('potentia') & (L.d > 1) & (L.ever == 0) & L.c; n = L[L.bad].groupby(['id', 'start']).size(); D = dets(bag); ts = np.array(sorted(D)); R = []
    for _, r in L[s].iterrows():
        if r.k < 0: continue
        j = np.abs(ts - r.t).argmin(); q = D[ts[j]] if abs(ts[j] - r.t) < .02 else []; rows = int(n.get((r.id, r.start), 0)); good = r.d < .5
        if not rows and not good: continue
        if not q: R.append((Path(bag).name, r.t, int(r.id), 'bad' if rows else 'good', rows, 'no detections', '', r.d, r.sz, max(r.sx, r.sy), r.hits, r.fov, '', 0, r.ox, r.oy)); continue
        a = np.array([(u[0], u[1]) for u in q]); h = np.hypot(a[:, 0] - r.ox, a[:, 1] - r.oy); i = h.argmin(); u = q[i]; w = 'leaf' if u[6] == 'person' else 'projection' if u[5] == 'L' and not u[6] else 'other'
        if h[i] > .3: w = 'no detection there'
        P = M['allp'][M['frames'][int(r.k)]]; pp = P[np.hypot(*(P - (r.x, r.y)).T).argmin()]; e = np.hypot(*(a - pp).T); e[i] = 99; o = e.argmin(); own = 'person without a detection' if e[o] > .5 else 'person has own, class' if q[o][6] == 'person' else 'person has own, no class'
        R.append((Path(bag).name, r.t, int(r.id), 'bad' if rows else 'good', rows, w, u[5], r.d, r.sz, max(r.sx, r.sy), r.hits, r.fov, own, e[o], r.ox, r.oy))
    return pd.DataFrame(R, columns='run t id kind rows route mask d height side hits fov own own_d ox oy'.split())
if __name__ == '__main__':
    with Pool(4) as P: D = pd.concat(P.map(one, A, chunksize=1))
    pd.set_option('display.width', 220); D.to_csv(J / 'eval/results/dev/class_start_1jan/starts.csv', index=False); B = D[D.kind == 'bad']
    print('starts on a person', (D.kind == 'good').sum(), D[D.kind == 'good'].route.value_counts().to_dict()); print('bad starts', len(B), 'rows of PD on nobody', B.rows.sum())
    print(B.groupby('route').rows.agg(['size', 'sum']).to_string()); print('mask of the detection'); print(B.groupby(['route', 'mask']).rows.agg(['size', 'sum']).to_string()); B = B.assign(dist=pd.cut(B.d, [0, .5, 1, 2, 99], labels=['<.5', '.5-1', '1-2', '>2']))
    print(B.groupby(['route', 'dist', 'own'], observed=True).rows.agg(['size', 'sum']).to_string()); print(B.groupby('route')[['height', 'side', 'hits', 'fov']].median().to_string()); print(D[D.kind == 'good'].groupby('route')[['height', 'side', 'hits', 'fov']].median().to_string())
