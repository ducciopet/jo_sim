#!/usr/bin/env python3
"""Still tracks that come back somewhere else (29/12): on /sins/tracker/tracks of recorded runs, a track not called dynamic in its last message, unseen for more than 1 s, seen again more than 2 m away (box centre to box centre) and more than the longer side of its two boxes. Boxes = messages of the track after the jump until it ends; false = published as an agent with no annotated agent within 1 m of the centre.
usage (evaluation container): still_jumps.py <runs dir of an arm> <arm> <windows dir>"""
import sys, glob, re, numpy as np, pandas as pd, rosbag2_py as rb; from multiprocessing import Pool; from rclpy.serialization import deserialize_message as de; from vision_msgs.msg import Detection3DArray
D, A, W = sys.argv[1:4]
def one(p):
    w = re.search(r'coda(\d+_s\d)$', p)[1]; g = pd.read_csv(f'{W}/coda{w}_gt.csv', keep_default_na=False); g = g[g['class'] != '']; G = {int(t): q[['x', 'y']].astype(float).to_numpy() for t, q in g.groupby('t_ns')}; ft = np.array(sorted(G)); T = {}; R = rb.SequentialReader(); R.open(rb.StorageOptions(uri=p, storage_id='mcap'), rb.ConverterOptions('', '')); R.set_filter(rb.StorageFilter(topics=['/sins/tracker/tracks']))
    while R.has_next():
        m = de(R.read_next()[1], Detection3DArray); t = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        for d in m.detections: T.setdefault(d.id, []).append((t, d.bbox.center.position.x, d.bbox.center.position.y, max(d.bbox.size.x, d.bbox.size.y), d.results[0].hypothesis.class_id if d.results else '', d.results[1].hypothesis.class_id if len(d.results) > 1 else ''))
    o = []
    for i, L in T.items():
        for k, (a, b) in enumerate(zip(L, L[1:])):
            gap = (b[0] - a[0]) / 1e9; j = np.hypot(a[1] - b[1], a[2] - b[2])
            if gap > 1 and j > max(2, a[3], b[3]) and a[4] != 'dynamic':
                N = L[k + 1:]; f = 0
                for q in N:
                    if q[4] in ('dynamic', 'potentially_dynamic'): c = ft[np.argmin(abs(ft - q[0]))]; f += abs(c - q[0]) < 1e8 and np.hypot(*(G[int(c)] - q[1:3]).T).min() > 1
                o.append((w, i, a[4], a[5], round(gap, 1), round(j, 1), round(j / gap, 1), b[5], len(N), f))
    return o
if __name__ == '__main__':
    with Pool(9) as P: X = pd.DataFrame(sum(P.map(one, sorted(glob.glob(f'{D}/*_r1/{A}_v2_coda*_s?')), chunksize=1), []), columns='w id state class_before gap_s jump_m speed class_after boxes_after false_after'.split())
    print(len(X), 'jumps in', X.w.nunique(), 'windows; with a class before and after', ((X.class_before != '') & (X.class_after != '')).sum(), '; false published boxes after them', X.false_after.sum()); print(X.groupby('w').agg(jumps=('id', 'size'), classed=('class_after', lambda s: (s != '').sum()), false_after=('false_after', 'sum')).T.to_string()); print(X.sort_values('false_after', ascending=False).head(15).to_string(index=False))
