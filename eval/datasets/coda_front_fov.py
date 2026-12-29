#!/usr/bin/env python3
"""Column in_fov of a CODa ground truth with the front camera where the images say it is (front_calib.yaml), not where CODa's file puts it. in_fov decides which still agents are scored, for every method.
Same criterion as coda_to_bag.in_camera_fov (box centre in the 960 x 540 image, > 0.5 m ahead). First with CODa's file (from the window's bag): it must give the stored column back. Only that column changes.
usage (evaluation container): coda_front_fov.py <windows dir> <front_calib.yaml> <out dir or -> <window> [...]"""
import sys, json, yaml, numpy as np, pandas as pd, rosbag2_py as rb; from pathlib import Path; from multiprocessing import Pool
sys.path[:0] = [str(Path(__file__).resolve().parents[1])]; from rclpy.serialization import deserialize_message as de; from sensor_msgs.msg import CameraInfo; from tf2_msgs.msg import TFMessage; from nav_msgs.msg import Odometry
D, Y, OUT = sys.argv[1:4]; C = yaml.safe_load(open(Y)); Vn = np.array(C['velodyne_T_camera']).reshape(4, 4)
def T(p, q): x, y, z, w = q.x, q.y, q.z, q.w; M = np.eye(4); M[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]; M[:3, 3] = p.x, p.y, p.z; return M
def msgs(b, k, ty):
    R = rb.SequentialReader(); R.open(rb.StorageOptions(uri=b, storage_id='mcap'), rb.ConverterOptions('', '')); R.set_filter(rb.StorageFilter(topics=[k]))
    while R.has_next(): yield de(R.read_next()[1], ty)
def one(w):
    b = f'{D}/coda{w}'; k = next(msgs(b, '/front_camera/camera/color/camera_info', CameraInfo)).k; Vf = next(T(a.transform.translation, a.transform.rotation) for m in msgs(b, '/tf_static', TFMessage) for a in m.transforms if a.child_frame_id == 'front_camera_depth_optical_frame')
    O = {m.header.stamp.sec * 10**9 + m.header.stamp.nanosec: T(m.pose.pose.position, m.pose.pose.orientation) for m in msgs(b + '_odom', '/odometry/filtered', Odometry)}; B = np.array(json.load(open(b + '_gt.json'))['T_base_velodyne']); ot = np.array(sorted(O)); g = pd.read_csv(b + '_gt.csv', dtype=str, keep_default_na=False); r = np.nonzero((g['class'] != '').to_numpy())[0]
    X = np.c_[g.loc[r, ['x', 'y', 'z']].astype(float), np.ones(len(r))]; t = g.loc[r, 't_ns'].astype(np.int64).to_numpy(); iv = {q: np.linalg.inv(O[int(ot[np.argmin(abs(ot - q))])] @ B) for q in np.unique(t)}; L = np.array([iv[q] @ x for q, x in zip(t, X)])
    def f(V, K): y = L @ np.linalg.inv(V).T; z = np.maximum(y[:, 2], 1e-6); u, v = K[0] * y[:, 0] / z + K[2], K[1] * y[:, 1] / z + K[3]; return (y[:, 2] > .5) & (u >= 0) & (u < 960) & (v >= 0) & (v < 540)
    s = g.loc[r, 'in_fov'].to_numpy() == 'True'; a, n = f(Vf, (k[0], k[4], k[2], k[5])), f(Vn, C['K'])
    if OUT != '-': g.loc[r, 'in_fov'] = np.where(n, 'True', 'False'); g.to_csv(f'{OUT}/coda{w}_gt.csv', index=False)
    return w, len(r), int((s != a).sum()), int(s.sum()), int(n.sum()), int((n & ~s).sum()), int((s & ~n).sum())
if __name__ == '__main__':
    with Pool(7) as p: R = pd.DataFrame(p.map(one, sys.argv[4:], chunksize=1), columns='window rows file_not_reproduced in_view_file in_view_corrected enter leave'.split())
    print(R.to_string(index=False)); print('all', R.iloc[:, 1:].sum().to_dict())
