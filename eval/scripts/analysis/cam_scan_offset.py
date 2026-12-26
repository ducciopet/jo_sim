"""Time between each LiDAR scan and the depth frame SINS pairs it with (nearest stamp), per CODa window and camera; share of the frames never used; how far an agent annotated as moving goes in that time.
usage (ROS container): cam_scan_offset.py <coda_windows dir>"""
import sys, csv, glob, os, numpy as np, rosbag2_py as r
from multiprocessing import Pool
from rclpy.serialization import deserialize_message as d
from sensor_msgs.msg import CameraInfo, PointCloud2
D = sys.argv[1]
def stamps(p, pat):
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=p, storage_id=''), r.ConverterOptions('', '')); T = {t.name: t.type for t in R.get_all_topics_and_types()}
    n = [t for t in T if pat in t and (T[t].endswith('CameraInfo'))]
    if not n: return None
    R.set_filter(r.StorageFilter(topics=n[:1])); o = []
    while R.has_next(): _, x, _ = R.read_next(); s = d(x, CameraInfo).header.stamp; o.append(s.sec + s.nanosec * 1e-9)
    return np.array(sorted(o))
def odo(p):
    from nav_msgs.msg import Odometry
    R = r.SequentialReader(); R.open(r.StorageOptions(uri=p, storage_id=''), r.ConverterOptions('', '')); R.set_filter(r.StorageFilter(topics=['/odometry/filtered'])); o = []
    while R.has_next(): _, x, _ = R.read_next(); s = d(x, Odometry).header.stamp; o.append(s.sec + s.nanosec * 1e-9)
    return np.array(sorted(o))
def one(w):
    c = f'{D}/coda{w}'; L = odo(c + '_odom'); out = []
    for cam, p in (('front', c), ('stereo', c + ('_stereo_tc' if w.startswith('10_') else '_stereo'))):
        S = stamps(p, 'depth' if cam == 'front' else 'color')
        if S is None or not len(S): continue
        i = np.array([np.argmin(abs(S - t)) for t in L]); dt = S[i] - L; q = abs(dt)
        out.append((w, cam, len(L), len(S), 1e3 * np.median(q), 1e3 * np.percentile(q, 90), 1e3 * q.max(), 100 * np.mean(q > .08), 100 * (1 - len(set(i)) / len(S)), 100 * (1 - len(set(i)) / len(i))))
    return out
if __name__ == '__main__':
    W = '0_w1 0_w2 0_w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
    print('window camera scans frames | |frame - scan| ms: median p90 max | scans beyond 80 ms % | frames never used % | scans that reuse a frame %')
    with Pool(4) as P:
        for o in P.map(one, W, chunksize=1):
            for x in o: print('%-6s %-6s %4d %4d | %5.1f %5.1f %6.1f | %5.1f | %5.1f | %5.1f' % x)
