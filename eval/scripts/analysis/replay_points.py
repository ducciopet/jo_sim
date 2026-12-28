#!/usr/bin/env python3
"""Input bag for a tracker-only replay in which the tracker also has the points of its boxes (27/12): fused/points_by_box is not in the recordings, so it is made again from the window's
own scans (LiDAR points inside each recorded box; the camera points are missing, so it is the cloud of the boxes OUT of the camera view that is right). Boxes and points are written
60 ms late: the recomputed /sins/lidar/above_ground is then always there first. usage (SINS container): replay_points.py <run bag> <window bag> <gt json> <out bag>"""
import json, sys, numpy as np, rosbag2_py as r
from rclpy.serialization import deserialize_message as des, serialize_message as ser
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import PointCloud2, PointField
RUN, WIN, GT, OUT = sys.argv[1:5]; F = '/sins/dbscan_detector/fused/'; DET = F + 'detections3d'; PTS = F + 'points_by_box'; LATE = 60_000_000
KEEP = [DET, '/tf', '/tf_static', '/odometry/filtered', '/yolo_seg_track/front_camera/detections', '/yolo_seg_track/stereo_camera/detections']
def reader(b, topics):
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=b, storage_id=''), r.ConverterOptions('', '')); T = R.get_all_topics_and_types(); R.set_filter(r.StorageFilter(topics=topics)); return R, T
ns = lambda s: s.sec * 10**9 + s.nanosec
def rot(q): x, y, z, w = q.x, q.y, q.z, q.w; return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
R, T = reader(RUN, KEEP); W = r.SequentialWriter(); W.open(r.StorageOptions(uri=OUT, storage_id='mcap'), r.ConverterOptions('', '')); D = {}; O = {}
for t in T:
    if t.name in KEEP: W.create_topic(t)
    if t.name == DET: q = t.offered_qos_profiles
W.create_topic(r.TopicMetadata(id=999, name=PTS, type='sensor_msgs/msg/PointCloud2', serialization_format='cdr', offered_qos_profiles=q)); Dt = get_message('vision_msgs/msg/Detection3DArray'); Ot = get_message('nav_msgs/msg/Odometry')
while R.has_next():
    a, b, c = R.read_next()
    if a == DET: m = des(b, Dt); D[ns(m.header.stamp)] = (m, c); W.write(a, b, c + LATE); continue
    if a == '/odometry/filtered': m = des(b, Ot); p = m.pose.pose; M = np.eye(4); M[:3, :3] = rot(p.orientation); M[:3, 3] = [p.position.x, p.position.y, p.position.z]; O[ns(m.header.stamp)] = M
    W.write(a, b, c)
B = np.array(json.load(open(GT))['T_base_velodyne']); ot = np.array(sorted(O)); V, _ = reader(WIN, ['/velodyne_points']); n = miss = 0
while V.has_next():
    a, b, c = V.read_next(); m = des(b, PointCloud2); t = ns(m.header.stamp)
    if t not in D: miss += 1; continue
    off = {f.name: f.offset for f in m.fields}; u = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step); P = np.stack([u[:, off[k]:off[k] + 4].copy().view(np.float32).ravel() for k in 'xyz'], 1).astype(float); P = P[np.isfinite(P).all(1)]; P = P[np.linalg.norm(P, axis=1) > .8]
    X = O[int(ot[np.argmin(np.abs(ot - t))])] @ B; P = P @ X[:3, :3].T + X[:3, 3]; d, rec = D[t]; L = []
    for k, q in enumerate(d.detections):
        o, z, s = q.bbox.center.position, q.bbox.center.orientation, q.bbox.size; yaw = np.arctan2(2 * (z.w * z.z + z.x * z.y), 1 - 2 * (z.y**2 + z.z**2)); c0, s0 = np.cos(yaw), np.sin(yaw); x, y = P[:, 0] - o.x, P[:, 1] - o.y
        i = P[(np.abs(c0 * x + s0 * y) <= s.x / 2 + .03) & (np.abs(-s0 * x + c0 * y) <= s.y / 2 + .03) & (np.abs(P[:, 2] - o.z) <= s.z / 2 + .03)]; N = len(i); i = i[::N // 150] if N > 500 else i; e = np.zeros(len(i), [('x', 'f4'), ('y', 'f4'), ('z', 'f4'), ('i', 'u4'), ('n', 'u4')]); e['x'], e['y'], e['z'] = i.T; e['i'] = k; e['n'] = N; L.append(e)
    e = np.concatenate(L) if L else np.zeros(0, 'V20'); o = PointCloud2(); o.header = d.header; o.height = 1; o.width = len(e); o.point_step = 20; o.row_step = 20 * len(e); o.is_dense = True; o.fields = [PointField(name=k, offset=4 * j, datatype=7 if j < 3 else 6, count=1) for j, k in enumerate(('x', 'y', 'z', 'det_idx', 'n'))]; o.data = e.tobytes(); W.write(PTS, ser(o), rec + LATE - 5_000_000); n += 1
print('scans with points', n, 'of', len(D), 'boxes messages; scans without boxes', miss)
