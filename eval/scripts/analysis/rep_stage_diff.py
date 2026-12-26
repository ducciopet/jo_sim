"""Two runs of the same window with the intermediate topics recorded: which stage differs first. Messages matched by header stamp, compared byte by byte (points sorted).
usage (ROS container): rep_stage_diff.py <dir> <run A> <run B>"""
import sys, hashlib, numpy as np, rosbag2_py as r
from pathlib import Path
from multiprocessing import Pool
from rclpy.serialization import deserialize_message as d
from rosidl_runtime_py.utilities import get_message as g
D, A, B = Path(sys.argv[1]), sys.argv[2], sys.argv[3]
def key(m, t):
    if t.endswith('camera_info'): return b''
    if 'PointCloud2' in type(m).__name__:
        if not m.data: return b'0'
        a = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step); return hashlib.md5(a[np.lexsort(a.T[::-1])].tobytes()).digest()
    if hasattr(m, 'markers'): return repr(sorted((k.ns, k.id, round(k.pose.position.x, 3), round(k.pose.position.y, 3), round(k.scale.x, 3), round(k.scale.y, 3)) for k in m.markers)).encode()
    if hasattr(m, 'detections'): return repr(sorted((round(getattr(q.bbox.center, 'position').x, 3), round(q.bbox.center.position.y, 3)) + tuple(h.hypothesis.class_id for h in q.results) for q in m.detections)).encode()
def one(n):
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=str(D / n), storage_id=''), r.ConverterOptions('', '')); T = {t.name: g(t.type) for t in R.get_all_topics_and_types() if not t.type.startswith('jo_msgs')}; O = {}
    while R.has_next():
        t, x, c = R.read_next()
        if t not in T: continue
        if t.startswith('/tf') or t.startswith('/odometry') or t.startswith('/perception') or t.endswith('tracks'): continue
        m = d(x, T[t]); st = m.markers[0].header.stamp if hasattr(m, 'markers') and m.markers else getattr(getattr(m, 'header', None), 'stamp', None)
        if st is None: continue
        O.setdefault(t, {})[st.sec * 10**9 + st.nanosec] = (key(m, t), c)
    return O
if __name__ == '__main__':
    with Pool(2) as P: a, b = P.map(one, [A, B])
    t0 = min(min(v) for k, v in a.items() if 'lidar/processed' in k)
    print(f'{A} vs {B}: topic | messages | stamps only in A / only in B | equal % of the common | first different, s from the start')
    for t in sorted(set(a) & set(b)):
        x, y = a[t], b[t]; k = sorted(set(x) & set(y)); e = np.array([x[i][0] == y[i][0] for i in k]); f = np.flatnonzero(~e) if len(k) else []; o1 = sorted(set(x) - set(y)); o2 = sorted(set(y) - set(x)); s = lambda o: ' '.join('%.1f' % ((i - t0) / 1e9) for i in o[:4])
        print(f'{t:50} {len(x):4}/{len(y):4} | {len(o1):3} [{s(o1)}] / {len(o2):3} [{s(o2)}] | {100 * e.mean() if len(e) else 0:5.1f} | {"%.1f" % ((k[f[0]] - t0) / 1e9) if len(f) else "-"}')
