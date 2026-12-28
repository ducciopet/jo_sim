#!/usr/bin/env python3
"""CODa window with the scans at their true instant (28/12). CODa's compensated scans (3d_comp) show the still scene as it was about 80 ms BEFORE their stamp, measured on LiDAR and poses alone
(eval/scripts/analysis/scan_skew.py): laid down with the pose of the stamp they are turned by 80 ms x turn rate. The cameras and the poses agree with each other. Here the scan of stamp t is stamped, and delivered, at
t + offset (-0.08); the odometry gives one pose per scan at that instant, interpolated from the original poses; the annotations get the scan's new stamp and are
placed with the pose of t - 0.04 (GT_POSE): they sit halfway, 34 ms from the points (box_on_points.py), and still agents wobble least there (measured without any score). Images untouched.
The first scan is left out (no pose before it).
usage: coda_scan_time.py <window prefix> <out prefix> [offset s] [--gt-only]      prefix = .../coda10_w2"""
import json, sys
from pathlib import Path
import numpy as np, pandas as pd
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
def rot(q): x, y, z, w = q; return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
class Poses:
    def __init__(s, t, p, q):
        s.t, s.p, s.q = np.asarray(t, np.int64), np.asarray(p, float), np.asarray(q, float).copy()
        for i in range(1, len(s.q)):
            if s.q[i] @ s.q[i - 1] < 0: s.q[i] *= -1
    def at(s, x):     # x [ns] -> position, quaternion (x y z w)
        d = (s.t - x) / 1e9; p = np.array([np.interp(0, d, s.p[:, k]) for k in range(3)]); q = np.array([np.interp(0, d, s.q[:, k]) for k in range(4)]); return p, q / np.linalg.norm(q)
GT_POSE = -40_000_000
def move_gt(g, P, off, re=None):
    """annotation rows (odom frame, pose of the stamp) -> the pose of stamp + off, restamped"""
    g = g.copy(); c = {}
    for i, t in zip(g.index, g.t_ns):
        if t not in c: a, b = P.at(t), P.at(t + off); A, B = rot(a[1]), rot(b[1]); c[t] = (B @ A.T, a[0], b[0], np.arctan2((B @ A.T)[1, 0], (B @ A.T)[0, 0]))
        if g.at[i, 'track_id'] == -1: continue
        R, pa, pb, dy = c[t]; g.loc[i, ['x', 'y', 'z']] = R @ (g.loc[i, ['x', 'y', 'z']].to_numpy(float) - pa) + pb; g.at[i, 'yaw'] = (g.at[i, 'yaw'] + dy + np.pi) % (2 * np.pi) - np.pi
    g['t_ns'] = g.t_ns + (off if re is None else re); return g
def main():
    a = [x for x in sys.argv[1:] if not x.startswith('--')]; src, out = Path(a[0]), Path(a[1]); off = int(round(float(a[2] if len(a) > 2 else -.08) * 1e9))
    from rosbags.highlevel import AnyReader
    from rosbags.rosbag2 import StoragePlugin, Writer
    from rosbags.typesys import Stores, get_typestore
    TS = get_typestore(Stores.ROS2_JAZZY); M = TS.types; H = 'std_msgs/msg/Header'; stamp = lambda n: M['builtin_interfaces/msg/Time'](sec=int(n // 10**9), nanosec=int(n % 10**9)); ns = lambda h: h.stamp.sec * 10**9 + h.stamp.nanosec
    with AnyReader([Path(f'{src}_odom')], default_typestore=TS) as r:
        O = [r.deserialize(x, c.msgtype) for c, _, x in r.messages([c for c in r.connections if c.topic == '/odometry/filtered'])]
    P = Poses([ns(o.header) for o in O], [[getattr(o.pose.pose.position, k) for k in 'xyz'] for o in O], [[getattr(o.pose.pose.orientation, k) for k in 'xyzw'] for o in O]); t0 = P.t[0]
    g = pd.read_csv(f'{src}_gt.csv', keep_default_na=False); f = g.track_id != -1; num = ['x', 'y', 'z', 'yaw']; g[num] = g[num].apply(pd.to_numeric, errors='coerce'); g = g[g.t_ns + off >= t0]; G = move_gt(g, P, GT_POSE, off); G.to_csv(f'{out}_gt.csv', index=False, float_format='%.4f')
    j = json.load(open(f'{src}_gt.json')); j['scan_time_offset_s'] = off / 1e9; j['gt_pose_offset_s'] = GT_POSE / 1e9; j['annotated_t_ns'] = [t + off for t in j['annotated_t_ns']]; j['t0_ns'] = int(P.t[1] + off); j['t1_ns'] += off; json.dump(j, open(f'{out}_gt.json', 'w'), indent=1)
    if '--gt-only' in sys.argv: return
    new = [int(t) + off for t in P.t if t + off >= t0]
    with Writer(Path(f'{out}_odom'), version=9, storage_plugin=StoragePlugin.MCAP) as w:
        co, ct = w.add_connection('/odometry/filtered', 'nav_msgs/msg/Odometry', typestore=TS), w.add_connection('/tf', 'tf2_msgs/msg/TFMessage', typestore=TS); pv = None; V3 = M['geometry_msgs/msg/Vector3']; QQ = M['geometry_msgs/msg/Quaternion']
        for t in new:
            p, q = P.at(t); v = np.zeros(3) if pv is None else rot(q).T @ (p - pv[1]) / ((t - pv[0]) / 1e9); pv = (t, p); h = M[H](stamp=stamp(t), frame_id='odom'); Q = QQ(*map(float, q))
            o = M['nav_msgs/msg/Odometry'](header=h, child_frame_id='base_link', pose=M['geometry_msgs/msg/PoseWithCovariance'](pose=M['geometry_msgs/msg/Pose'](position=M['geometry_msgs/msg/Point'](*map(float, p)), orientation=Q), covariance=np.zeros(36)), twist=M['geometry_msgs/msg/TwistWithCovariance'](twist=M['geometry_msgs/msg/Twist'](linear=V3(*map(float, v)), angular=V3(0., 0., 0.)), covariance=np.zeros(36)))
            w.write(co, t, TS.serialize_cdr(o, 'nav_msgs/msg/Odometry')); w.write(ct, t, TS.serialize_cdr(M['tf2_msgs/msg/TFMessage'](transforms=[M['geometry_msgs/msg/TransformStamped'](header=h, child_frame_id='base_link', transform=M['geometry_msgs/msg/Transform'](translation=V3(*map(float, p)), rotation=Q))]), 'tf2_msgs/msg/TFMessage'))
    with AnyReader([src], default_typestore=TS) as r, Writer(out, version=9, storage_plugin=StoragePlugin.MCAP) as w:
        C = {c.id: w.add_connection(c.topic, c.msgtype, typestore=TS, **({'offered_qos_profiles': c.ext.offered_qos_profiles} if c.ext.offered_qos_profiles else {})) for c in r.connections}
        n = 0
        def rows():
            hold = []       # images and scans in time order again: only the scans move, by less than one period
            import heapq; k = 0
            for c, t, x in r.messages():
                if c.topic == '/velodyne_points':
                    if t + off < t0: continue
                    # header stamp is the first field after the 4 byte encapsulation: sec int32, nanosec uint32
                    x = bytearray(x); s = int.from_bytes(x[4:8], 'little') * 10**9 + int.from_bytes(x[8:12], 'little') + off; x[4:8] = (s // 10**9).to_bytes(4, 'little'); x[8:12] = (s % 10**9).to_bytes(4, 'little'); x = bytes(x); t += off
                elif c.topic == '/tf_static': continue      # written apart, below
                heapq.heappush(hold, (t, k, c.id, x)); k += 1
                while hold and hold[0][0] < t - 3 * abs(off) - 2e8: y = heapq.heappop(hold); yield y
            while hold: yield heapq.heappop(hold)
        # /tf_static is written out of time order in the windows and AnyReader skips it without a word: read with rosbag2_py, put first
        import rosbag2_py as rb
        R = rb.SequentialReader(); R.open(rb.StorageOptions(uri=str(src), storage_id=''), rb.ConverterOptions('', '')); R.set_filter(rb.StorageFilter(topics=['/tf_static'])); st = []
        while R.has_next(): st.append(R.read_next()[1])
        it = rows(); first = next(it); ct = [c.id for c in r.connections if c.topic == '/tf_static']; assert len(st) == 1 and len(ct) == 1, (len(st), ct)
        w.write(C[ct[0]], min(first[0], new[0]) - 1, st[0]); n += 1
        import itertools
        for t, _, c, x in itertools.chain([first], it): w.write(C[c], t, x); n += 1
        total = sum(c.msgcount for c in r.connections); gone = len(P.t) - len(new); assert n == total - gone, f'{n} messages written, {total} in the source, {gone} scans left out'
    print(f'{out.name}: {len(new)} scans, {n} messages')
if __name__ == '__main__': main()
