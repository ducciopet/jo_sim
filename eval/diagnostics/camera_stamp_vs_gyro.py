#!/usr/bin/env python3
"""True time offset of each sensor's stamps from the robot's rotation (no ground truth, no tracking): yaw rate seen by the colour images, the depth images (phase correlation of
consecutive frames) and the LiDAR scans (circular correlation of the range profile), each against the gyro of the same recording. offset = stamp - instant shown (positive: the stamp is late).
Fitted on the whole range and on 6 equal parts (spread = uncertainty). usage (evaluation container): camera_stamp_vs_gyro.py <sensor bag> <t from> <t to> [camera]"""
import sys, struct, numpy as np, cv2, rosbag2_py
from rclpy.serialization import deserialize_message; from sensor_msgs.msg import CompressedImage, PointCloud2, Imu, CameraInfo
B, A, Z = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]); C = sys.argv[4] if len(sys.argv) > 4 else 'front_camera'; cv2.setNumThreads(1)
K = {f'/{C}/camera/color/image_raw/compressed': 'color', f'/{C}/camera/depth/image_rect_raw/compressedDepth': 'depth', '/velodyne_points': 'lidar', '/imu/data': 'imu', f'/{C}/camera/color/camera_info': 'ci', f'/{C}/camera/depth/camera_info': 'di'}
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=B, storage_id='mcap'), rosbag2_py.ConverterOptions('', '')); r.set_filter(rosbag2_py.StorageFilter(topics=list(K)))
t0 = None; F = {}; prev = {}; out = {'color': [], 'depth': [], 'lidar': [], 'imu': []}; win = {}
def shift(k, t, im, f):
    if k in prev and 0 < t - prev[k][0] < .2:
        w = win.setdefault(k, cv2.createHanningWindow(im.shape[::-1], cv2.CV_32F)); (dx, _), q = cv2.phaseCorrelate(prev[k][1], im, w); out[k].append(((t + prev[k][0]) / 2, np.arctan(dx / f) / (t - prev[k][0]), q))
    prev[k] = (t, im)
while r.has_next():
    k, d, tb = r.read_next(); k = K[k]; t0 = t0 or tb
    if tb < t0 + A * 1e9 and k not in ('ci', 'di'): continue
    if tb > t0 + Z * 1e9: break
    if k in ('ci', 'di'):
        if k not in F: m = deserialize_message(d, CameraInfo); F[k] = m.k[0]
        continue
    s, ns = struct.unpack_from('<iI', d, 4); t = s + ns / 1e9 - t0 / 1e9
    if k == 'imu': m = deserialize_message(d, Imu); w = m.angular_velocity; out['imu'].append((t, w.x, w.y, w.z)); continue
    if k == 'color': m = deserialize_message(d, CompressedImage); im = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_4).astype(np.float32); shift(k, t, im, F['ci'] / 4)
    elif k == 'depth':
        m = deserialize_message(d, CompressedImage); z = cv2.imdecode(np.frombuffer(bytes(m.data)[12:], np.uint8), cv2.IMREAD_UNCHANGED)[::2, ::2].astype(np.float32); shift(k, t, np.clip(cv2.medianBlur(np.where((z > 0) & (z < 6000), 1000. / np.maximum(z, 200) * 1000, 0).astype(np.float32), 5), 0, 3000), F['di'] / 2)
    else:
        m = deserialize_message(d, PointCloud2); o = {f.name: f.offset for f in m.fields}; a = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step); x, y, z = (a[:, o[c]:o[c] + 4].copy().view(np.float32)[:, 0] for c in 'xyz'); g = np.isfinite(x) & (np.abs(z) < .4); x, y = x[g], y[g]; R = np.hypot(x, y); g = R > .8
        N = 1440; b = ((np.arctan2(y[g], x[g]) + np.pi) / (2 * np.pi) * N).astype(int) % N; p = np.full(N, 20.); np.minimum.at(p, b, R[g]); p = 1 / p; p = p - p.mean(); f = np.fft.rfft(p)
        if k in prev and 0 < t - prev[k][0] < .2:
            c = np.fft.irfft(prev[k][1].conj() * f, N * 8); i = int(np.argmax(c)); q = c[i]; i = i - N * 8 if i > N * 4 else i; out[k].append(((t + prev[k][0]) / 2, -i * 2 * np.pi / (N * 8) / (t - prev[k][0]), q))
        prev[k] = (t, f)
I = np.array(out['imu']); ti = I[:, 0]; ax = 1 + int(np.argmax(I[:, 1:].std(0))); cum = np.concatenate([[0], np.cumsum((I[1:, ax] + I[:-1, ax]) / 2 * np.diff(ti))]); print('gyro axis', 'xyz'[ax - 1], 'std rad/s %.2f' % I[:, ax].std(), 'samples', len(I))
rate = lambda t, h: (np.interp(t + h / 2, ti, cum) - np.interp(t - h / 2, ti, cum)) / h
L = np.arange(-.4, .4001, .005)
def fit(a, h):
    c = []
    for l in L:
        g = rate(a[:, 0] - l, h); c.append(np.corrcoef(g, a[:, 1])[0, 1])
    c = np.array(c); j = int(np.argmax(np.abs(c))); e = 0
    if 0 < j < len(L) - 1: y0, y1, y2 = np.abs(c[j - 1:j + 2]); e = .5 * (y0 - y2) / (y0 - 2 * y1 + y2)
    return (L[j] + e * .005) * 1e3, c[j]
for k in ('lidar', 'color', 'depth'):
    a = np.array(out[k]); h = np.median(np.diff(a[:, 0])); a = a[np.abs(a[:, 1]) < 3]; P = [p for p in np.array_split(a, 6) if rate(p[:, 0], h).std() > .05]; f = fit(a, h); print('%-6s %5d pairs  offset %+6.1f ms (corr %+.2f)  parts %s' % (k, len(a), *f, ' '.join('%+.0f(%.2f)' % fit(p, h) for p in P)), flush=True)
