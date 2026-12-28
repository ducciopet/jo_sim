#!/usr/bin/env python3
"""What is joined in the fusion when the camera frame and the scan are of different instants (28/12; diagnosis runs with the clouds of every sensor recorded). Annotated agents with no other agent within 0.6 m, moving (> 0.5 m/s) or
still (control: same sensors, no motion). For each scan and camera frame the fusion takes (at most 80 ms before the scan):
 shift  = camera centroid - LiDAR centroid along the direction of motion (still: along the box's yaw), points in the annotated box + 0.3 m;
 grow   = length along that direction of the union of the points - of the LiDAR points alone (2nd..98th percentile);
 boxes  = fused boxes on the agent (centre in the box + 0.4 m) and the sensors each is made of.
usage (SINS container): fusion_instants.py <coda_windows dir> <out csv> <run bag>=<window> ..."""
import csv, sys, numpy as np, rosbag2_py as r
from multiprocessing import Pool
from collections import Counter, defaultdict
from rclpy.serialization import deserialize_message as de
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc
from vision_msgs.msg import Detection3DArray
D, OUT = sys.argv[1:3]
def one(a):
    p, w = a.split('='); R = r.SequentialReader(); R.open(r.StorageOptions(uri=p, storage_id=''), r.ConverterOptions('', '')); C = {'/sins/lidar/processed': 'L', '/sins/front_camera/depth/processed': 'front', '/sins/stereo_camera/depth/processed': 'stereo'}; F = '/sins/dbscan_detector/fused/detections3d'
    R.set_filter(r.StorageFilter(topics=list(C) + [F])); cl = defaultdict(dict); fu = {}
    while R.has_next():
        k, x, _ = R.read_next()
        if k == F: m = de(x, Detection3DArray); fu[m.header.stamp.sec + m.header.stamp.nanosec * 1e-9] = [(d.bbox.center.position.x, d.bbox.center.position.y, max(d.bbox.size.x, d.bbox.size.y), d.results[0].hypothesis.class_id if d.results else '?') for d in m.detections]; continue
        m = de(x, PointCloud2); q = pc.read_points(m, field_names=('x', 'y', 'z')); cl[C[k]][m.header.stamp.sec + m.header.stamp.nanosec * 1e-9] = np.column_stack([q['x'], q['y'], q['z']]).astype(float)
    T = defaultdict(list)
    for g in csv.DictReader(open(f'{D}/coda{w}_gt.csv')):
        if g['class']: T[int(g['track_id'])].append((int(g['t_ns']) / 1e9, *(float(g[k]) for k in ('x', 'y', 'z', 'l', 'w', 'h', 'yaw')), g['class']))
    A = {}
    for i, v in T.items():
        v.sort(); t = np.array([x[0] for x in v]); X = np.array([x[1:4] for x in v]); A[i] = (t, X, v[0][4:7], np.unwrap([x[7] for x in v]), v[0][8])
    ks = {k: np.array(sorted(v)) for k, v in cl.items()}; O = []
    for t in ks['L']:
        if t not in fu: continue
        here = {}
        for i, (tt, X, sz, yw, c) in A.items():
            if len(tt) < 6 or t < tt[0] or t > tt[-1]: continue
            j = np.searchsorted(tt, t)
            if j and tt[min(j, len(tt) - 1)] - tt[j - 1] > .45: continue
            at = lambda s: np.array([np.interp(s, tt, X[:, k]) for k in range(3)]); lo, hi = max(tt[0], t - .5), min(tt[-1], t + .5); here[i] = (at(t), (at(hi) - at(lo))[:2] / max(hi - lo, .1), sz, np.interp(t, tt, yw), c)
        for i, (x, v, sz, yw, c) in here.items():
            if any(k != i and np.hypot(*(o[0] - x)[:2]) < .6 + max(o[2][:2]) / 2 + max(sz[:2]) / 2 for k, o in here.items()): continue
            sp = np.hypot(*v)
            if .15 < sp < .5: continue
            u = v / sp if sp >= .5 else np.array([np.cos(yw), np.sin(yw)]); cs, sn = np.cos(yw), np.sin(yw)
            def pts(P):
                d = P - x; a, b = cs * d[:, 0] + sn * d[:, 1], -sn * d[:, 0] + cs * d[:, 1]; return (d[(np.abs(a) <= sz[0] / 2 + .3) & (np.abs(b) <= sz[1] / 2 + .3) & (np.abs(d[:, 2]) <= sz[2] / 2 + .2)][:, :2]) @ u
            l = pts(cl['L'][t])
            if len(l) < 15: continue
            ext = lambda q: np.quantile(q, .98) - np.quantile(q, .02); B = [(b[3], b[2]) for b in fu[t] if (lambda dx, dy: abs(cs * dx + sn * dy) <= sz[0] / 2 + .4 and abs(-sn * dx + cs * dy) <= sz[1] / 2 + .4)(b[0] - x[0], b[1] - x[1])]
            for cam in ('front', 'stereo'):
                k = ks.get(cam, np.zeros(0)); k = k[(k <= t + 1e-4) & (k >= t - .08)]
                if not len(k): continue
                q = pts(cl[cam][k[-1]])
                if len(q) < 15: continue
                O.append((w, round(t, 3), i, c, cam, round(sp, 2), round((t - k[-1]) * 1e3), round(q.mean() - l.mean(), 3), round(ext(np.r_[q, l]) - ext(l), 3), round(ext(l), 3), len(B), '|'.join(sorted(b[0] for b in B))))
    return O
if __name__ == '__main__':
    with Pool(4) as P: O = sum(P.map(one, sys.argv[3:]), [])
    h = 'w t id cls cam speed frame_age_ms shift grow lidar_len boxes made_of'.split(); f = csv.writer(open(OUT, 'w')); f.writerow(h); f.writerows(O); print(len(O), 'rows')
    for cam in ('front', 'stereo'):
        for nm, lo, hi in (('still', 0, .15), ('0.5-1 m/s', .5, 1), ('1-1.5 m/s', 1, 1.5), ('1.5-2.5 m/s', 1.5, 2.5), ('> 2.5 m/s', 2.5, 99)):
            q = [o for o in O if o[4] == cam and lo <= o[5] < hi]
            if not q: continue
            s, g, a = (np.array([o[k] for o in q]) for k in (7, 8, 6)); two = [o for o in q if o[10] >= 2]; sep = [o for o in two if any(m == 'L' for m in o[11].split('|')) and any('L' not in m for m in o[11].split('|'))]
            print(f'{cam:6s} {nm:12s} rows {len(q):5d} agents {len({(o[0], o[2]) for o in q}):3d} | frame age ms median {np.median(a):.0f} p90 {np.quantile(a, .9):.0f} | shift cm median {100 * np.median(s):+.0f} | grow cm median {100 * np.median(g):.0f} p90 {100 * np.quantile(g, .9):.0f} | 2+ boxes {len(two) / len(q):.1%}, one LiDAR and one camera only {len(sep) / len(q):.1%}')
    print(Counter(m for o in O for m in o[11].split('|')))
