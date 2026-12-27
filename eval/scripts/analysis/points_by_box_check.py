"""points_by_box_check.py <recorded bag> [<replay bag> ...]: (1) fused/points_by_box holds what the tracker reads of fused/clusters: every point of a box of up to 500,
the points of the surface shift for a larger one, and the real number; (2) tracks of the arms of points_by_box_replay.sh, scan by scan."""
import sys, numpy as np, rosbag2_py as r
from rclpy.serialization import deserialize_message as d
from rosidl_runtime_py.utilities import get_message as g
def read(b, want):
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=b, storage_id=''), r.ConverterOptions('', '')); Y = {t.name: t.type for t in R.get_all_topics_and_types()}; R.set_filter(r.StorageFilter(topics=want)); o = {t: {} for t in want}
    while R.has_next(): t, x, _ = R.read_next(); m = d(x, g(Y[t])); o[t][m.header.stamp.sec * 10**9 + m.header.stamp.nanosec] = m
    return o
def arr(m, fields):
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step); f = {q.name: q for q in m.fields}
    return [a[:, f[n].offset:f[n].offset + 4].copy().view(np.uint32 if f[n].datatype == 6 else np.float32).ravel() for n in fields]
F, B = '/sins/dbscan_detector/fused/clusters', '/sins/dbscan_detector/fused/points_by_box'; q = read(sys.argv[1], [F, B]); T = set(q[F]) & set(q[B]); boxes = bad = large = 0; sz = {F: [], B: []}
for t in T:
    x, y, z, i = arr(q[F][t], ['x', 'y', 'z', 'det_idx']); X, Y, Z, I, N = arr(q[B][t], ['x', 'y', 'z', 'det_idx', 'n']); P, Q = np.c_[x, y, z], np.c_[X, Y, Z]; i = (i + .5).astype(int)
    for k in sorted(set(i) | set(I.tolist())):
        a, b = P[i == k], Q[I == k]; n = len(a); e = a[::n // 150] if n > 500 else a; boxes += 1; large += n > 500; bad += not (np.array_equal(e, b) and (N[I == k] == n).all())
        if n > 500: e2 = a[::max(1, n // 150)]; s2 = b[::max(1, len(b) // 150)]; bad += not np.array_equal(e2, s2)
    for c in sz: sz[c].append(len(q[c][t].data) / 1e3)
print(f'scans with clusters {len(q[F])}, by box {len(q[B])}, both {len(T)}; boxes {boxes}, above 500 points {large}, different {bad}')
for c in sz: print(f'  {c}: median {np.median(sz[c]):.0f} kB, max {max(sz[c]):.0f} kB, scans above 400 kB {np.mean(np.array(sz[c]) > 400):.0%}')
for b in sys.argv[2:]:
    q = read(b, ['/off/tracks', '/off2/tracks', '/on/tracks', '/off/obstacles', '/on/obstacles', '/off2/obstacles'])
    k = lambda m: [(o.track_id, o.status, o.pose.position.x, o.pose.position.y, o.size.x, o.size.y) for o in m.obstacles] if hasattr(m, 'obstacles') else [(x.id, x.results[0].hypothesis.class_id, x.bbox.center.position.x, x.bbox.center.position.y) for x in m.detections]
    for s in ('tracks', 'obstacles'):
        for a, c in (('off', 'off2'), ('off', 'on')):
            A, C = q[f'/{a}/{s}'], q[f'/{c}/{s}']; t = set(A) & set(C); print(f'{b}: {s} {a} vs {c}: identical {sum(k(A[u]) == k(C[u]) for u in t)} of {len(t)} scans ({len(A)}, {len(C)})')
