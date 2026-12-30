#!/usr/bin/env python3
"""CODa window with every input at its measured instant (30/12). Source: a window "_s" (coda_scan_time.py: all scans moved by a constant -80 ms; seq 0 and 10 with the corrected front camera). Measured without any score, see FUTURE_WORK "Input faults":
 - scans: DL = what the constant -80 ms moved too far, per window (mean of scan_skew.py and the ICP yaw fit; 0 = right as it is, or too few turns to tell; 2_s3: 53 measured, remade with it -30 was left, so 38 = the middle). Stamp and delivery moved, pose interpolated from the ORIGINAL odometry.
 - front ZED colour: real instant = stamp + CO, per recording (image_lag_yaw.py). Depth: every depth frame is the shot of the colour frame before it (one to one, 8 windows of 8, 10-70 ms later, never one skipped), so it gets the instant of that colour frame.
 - annotations: same places, only the scan's new stamp. Stereo: untouched (hard links).
usage (ROS image): coda_true_instants.py <original windows dir> <out dir> <source _s window prefix> [...]      .../coda10_s2 -> <out dir>/coda10_t2"""
import csv, heapq, json, sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np, rosbag2_py as rb
from rclpy.serialization import deserialize_message as de, serialize_message as se
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
DL = {'0_s1': 0, '0_s2': 14, '0_s3': 9, '10_s1': 25, '10_s2': 18, '10_s3': 0, '10_s4': 20, '10_s5': 0, '16_s1': 10, '2_s1': 0, '2_s2': 28, '2_s3': 38, '2_s4': 28, '3_s1': 16, '3_s2': 39, '18_s1': 6, '18_s2': 0, '18_s3': 35}
CO = {'0': -180, '10': -70}
C = '/front_camera/camera/color/'; Z = '/front_camera/camera/depth/'; NS = 10**9
stamp = lambda x: int.from_bytes(x[4:8], 'little') * NS + int.from_bytes(x[8:12], 'little')      # header first, little endian CDR
def put(x, t): x = bytearray(x); x[4:8] = (t // NS).to_bytes(4, 'little'); x[8:12] = (t % NS).to_bytes(4, 'little'); return bytes(x)
def reader(p, only=None):
    R = rb.SequentialReader(); R.open(rb.StorageOptions(uri=str(p), storage_id='mcap'), rb.ConverterOptions('', ''))
    if only: R.set_filter(rb.StorageFilter(topics=only))
    return R
def writer(p, topics):
    W = rb.SequentialWriter(); W.open(rb.StorageOptions(uri=str(p), storage_id='mcap'), rb.ConverterOptions('', ''))
    for t in topics: W.create_topic(t)
    return W
def rot(q): x, y, z, w = q; return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
def one(a):
    orig, out, src = Path(a[0]), Path(a[1]), Path(a[2]); w = src.name.removeprefix('coda'); dst = out / ('coda' + w.replace('_s', '_t')); dl = DL[w] * 10**6; co = CO.get(w.split('_')[0]); co = None if co is None else co * 10**6
    # colour stamps -> instant of every depth stamp
    M = {}
    if co is not None:
        c, d = [], []; R = reader(src, [C + 'camera_info', Z + 'camera_info'])
        while R.has_next(): k, x, _ = R.read_next(); (c if k.startswith(C) else d).append(stamp(x))
        c = np.array(c); used = []
        for t in d:
            i = int(np.searchsorted(c, t, 'right')) - 1
            if i < 0: continue                                      # a first depth frame whose colour is not in the window: left out
            assert t - c[i] < 80e6, (w, t, (t - c[i]) / 1e6); used.append(i); M[t] = int(c[i]) + co
        assert len(set(used)) == len(used), w
    R = reader(src); T = R.get_all_topics_and_types(); W = writer(dst, T); H = []; n = {}; left = 0; k0 = 0; st = None; moved = []
    def flush(until):
        while H and H[0][0] < until: t, _, k, x = heapq.heappop(H); W.write(k, x, t)
    first = None; rows = []
    while R.has_next():
        k, x, t = R.read_next()
        if k == '/tf_static': assert st is None; st = x; continue
        s = stamp(x)
        if k == '/velodyne_points': v = s + dl; moved.append(v)
        elif k.startswith(C): v = s + co
        elif k.startswith(Z):
            if s not in M: left += 1; continue
            v = M[s]
        else: raise SystemExit(f'topic not expected: {k}')
        if first is None: first = t; W.write('/tf_static', st, t - NS) if st is not None else None; early = st is not None
        heapq.heappush(H, (t + v - s, k0, k, put(x, v))); k0 += 1; n[k] = n.get(k, 0) + 1; flush(t - 4 * 10**8)
    flush(1 << 62)
    if not early: W.write('/tf_static', st, first - NS)
    del W
    # odometry: the original poses at the new instants
    O = []; R = reader(orig / ('coda' + w.replace('_s', '_w') + '_odom'), ['/odometry/filtered'])
    while R.has_next(): O.append(de(R.read_next()[1], Odometry))
    ot = np.array([o.header.stamp.sec * NS + o.header.stamp.nanosec for o in O], np.int64); P = np.array([[getattr(o.pose.pose.position, q) for q in 'xyz'] for o in O]); Q = np.array([[getattr(o.pose.pose.orientation, q) for q in 'xyzw'] for o in O])
    for i in range(1, len(Q)):
        if Q[i] @ Q[i-1] < 0: Q[i] *= -1
    def at(v): e = (ot - v) / 1e9; p = np.array([np.interp(0, e, P[:, j]) for j in range(3)]); q = np.array([np.interp(0, e, Q[:, j]) for j in range(4)]); return p, q / np.linalg.norm(q)
    R = reader(f'{src}_odom'); W = writer(f'{dst}_odom', R.get_all_topics_and_types()); S = []; pv = None
    while R.has_next():
        k, x, t = R.read_next()
        if k == '/odometry/filtered': S.append(de(x, Odometry))
    assert len(S) == len(moved), (w, len(S), len(moved))
    for o, v in zip(S, moved):
        assert o.header.stamp.sec * NS + o.header.stamp.nanosec + dl == v and ot[0] <= v <= ot[-1], w
        p, q = at(v); vel = np.zeros(3) if pv is None else rot(q).T @ (p - pv[1]) / ((v - pv[0]) / 1e9); pv = (v, p)
        o.header.stamp.sec, o.header.stamp.nanosec = v // NS, v % NS; a_ = o.pose.pose.position; b_ = o.pose.pose.orientation; a_.x, a_.y, a_.z = map(float, p); b_.x, b_.y, b_.z, b_.w = map(float, q); l = o.twist.twist.linear; l.x, l.y, l.z = map(float, vel)
        f = TransformStamped(header=o.header, child_frame_id=o.child_frame_id); f.transform.translation.x, f.transform.translation.y, f.transform.translation.z = map(float, p); f.transform.rotation = b_
        W.write('/odometry/filtered', se(o), v); W.write('/tf', se(TFMessage(transforms=[f])), v)
    del W
    # annotations: only the stamps (both versions of in_fov where there are two)
    E = [(Path(f'{src}_gt.csv'), Path(f'{dst}_gt.csv'))]; fv = src.parents[1] / 'coda_windows_fov' / f'{src.name}_gt.csv'
    if fv.exists(): E = [(fv, E[0][1])]
    for a_, b_ in E:
        with open(a_, newline='') as f, open(b_, 'w', newline='') as g:
            r = csv.DictReader(f); y = csv.DictWriter(g, r.fieldnames, lineterminator='\n'); y.writeheader()
            for z in r: z['t_ns'] = str(int(z['t_ns']) + dl); y.writerow(z)
    j = json.load(open(f'{src}_gt.json')); j['scan_time_offset_s'] = round(-.08 + dl / 1e9, 4); j['annotated_t_ns'] = [t + dl for t in j['annotated_t_ns']]; j['t0_ns'] += dl; j['t1_ns'] += dl; j['front_time_offset_s'] = None if co is None else co / 1e9; json.dump(j, open(f'{dst}_gt.json', 'w'), indent=1)
    return f'{dst.name}: scans {len(moved)} moved {dl / 1e6:+.0f} ms, front {None if co is None else co / 1e6} ms, messages {n}, depth frames without their colour {left}'
if __name__ == '__main__':
    Path(sys.argv[2]).mkdir(parents=True, exist_ok=True)
    with Pool(4) as P:
        for l in P.imap(one, [(sys.argv[1], sys.argv[2], x) for x in sys.argv[3:]]): print(l, flush=True)
