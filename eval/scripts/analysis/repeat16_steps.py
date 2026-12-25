"""24 runs of 25/12: per-scan age of the published boxes and tracks in steps of 25 ms (simulated clock), and stereo clouds missing at the first and last count of 50. env SET=repeat17_aw ARM=SP for the second set. usage (ROS container): repeat16_steps.py"""
import os, re, numpy as np, rosbag2_py as r
from collections import Counter
from pathlib import Path
from multiprocessing import Pool
from rclpy.serialization import deserialize_message as d
from rosidl_runtime_py.utilities import get_message as g
ARMS = ('BH', os.environ.get('ARM', 'RP'))
N = Path.home() / 'datasets_SINS/derived/sins_final/dev' / os.environ.get('SET', 'repeat16_aw') / 'coda'; T = ('/sins/dbscan_detector/fused/detections3d', '/sins/tracker/tracks')
def one(key):
    a, w, k = key; D = N / a / f'{w}_r{k}'; D = D.with_name(D.name + '_rerun') if (D / 'selected.json').exists() and '"use": "rerun"' in (D / 'selected.json').read_text() else D; b = next(p for p in D.iterdir() if p.is_dir() and not p.name.endswith('_logs'))
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=str(b), storage_id=''), r.ConverterOptions('', '')); Y = {t.name: t.type for t in R.get_all_topics_and_types()}; R.set_filter(r.StorageFilter(topics=list(T))); o = {t: [] for t in T}
    while R.has_next():
        t, x, c = R.read_next(); s = d(x, g(Y[t])).header.stamp; o[t].append((c - s.sec * 10**9 - s.nanosec) / 1e6)
    t = next(D.glob('*_logs/det.log')).read_text(errors='replace'); f = lambda s: [float(x) for x in re.findall(r'\[INFO\] \[([\d.]+)\] \[preprocessing_node\]: ' + s, t)]
    li, q = f('lidar timing'), f(r'\[stereo_camera\] camera timing'); lag = [(q[i] - li[i]) * 10 for i in range(min(len(q), len(li)))]
    return key, o, lag
if __name__ == '__main__':
    with Pool(12) as P: A = P.map(one, [(a, w, k) for w in os.environ.get('WINDOWS', '18_w1 2_w3 16_w1 3_w1').split() for a in ARMS for k in (1, 2, 3)], chunksize=1)
    for (a, w, k), o, lag in A:
        s = []
        for t in T: q = Counter(int(round(x / 25)) * 25 for x in o[t]); s.append('mean %.1f %s >100ms %.1f%%' % (np.mean(o[t]), {z: round(100 * n / len(o[t])) for z, n in sorted(q.items())}, 100 * np.mean(np.array(o[t]) > 100)))
        print(w, a, f'r{k}', '| boxes', s[0], '| tracks', s[1], '| missing first %.1f last %.1f' % (lag[0], lag[-1]))
    for a in ARMS: print(a, 'mean over the runs, ms: boxes %.1f tracks %.1f' % tuple(np.mean([np.mean(o[t]) for (b, *_), o, _ in A if b == a]) for t in T))
    M = {a: np.mean([np.mean(o[T[1]]) for (b, *_), o, _ in A if b == a]) for a in ARMS}; print('tracks, %s - BH: %+.1f ms (rule of repeat17: limit +2)' % (ARMS[1], M[ARMS[1]] - M['BH']))
