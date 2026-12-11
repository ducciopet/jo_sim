#!/usr/bin/env python3
"""LV-DOT input bag (ROS1) for a CODa window WITHOUT the ZED (sequence 16): /velodyne_points + /odometry/filtered from the window and odometry bags
(as run_lvdot_coda.sh) and, in place of the ZED RGB-D, the rectified stereo pair of the window's _stereo bag turned into a RealSense-style RGB-D:
/front_camera/camera/color/image_raw (rgb8, left) + camera_info and /front_camera/camera/depth/image_rect_raw (16UC1 mm, aligned to the left image) + camera_info.
Depth = exactly the algorithm of eval/adapters/stereo_depth_node.py (SGBM 3-way on the pair downscaled by 0.5, num_disparities 96, block 5, depth = fx*B/d,
B = -Tx/fx of the right camera's P, invalid or > 20 m = 0), computed offline per pair with the same OpenCV calls. Input adapter only.
usage: make_input_lvdot_stereo.py <window dir e.g. bags/coda/coda16_w1> <out.bag>   (needs <window>_odom and <window>_stereo next to the window)"""
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.rosbag1 import Reader, Writer
from rosbags.typesys import Stores, get_typestore

win, out = Path(sys.argv[1]), Path(sys.argv[2])
ts1 = get_typestore(Stores.ROS1_NOETIC)
Image, CameraInfo, Header, RegionOfInterest = (ts1.types[n] for n in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CameraInfo', 'std_msgs/msg/Header', 'sensor_msgs/msg/RegionOfInterest'))
Time = ts1.types['builtin_interfaces/msg/Time']
tmp = out.with_suffix('.raw.bag')
for f in (out, tmp):
    f.unlink(missing_ok=True)
subprocess.run(['rosbags-convert', '--src', str(win), f'{win}_odom', '--dst', str(tmp), '--dst-typestore', 'ros1_noetic',
                '--include-topic', '/velodyne_points', '/odometry/filtered'], check=True)

SCALE, MAXD = 0.5, 20.0
import os
# INPUT-SIDE image scale (27/11): LV-DOT's UVdetector::extract_U_map keeps histSize = depth.rows / depth_skip_pixel in a uint8_t, which overflows to 0 for 1024 rows / 2 = 512 (division by zero -> out-of-range index ->
# segmentation fault of detector_node, the cause of the 'no output' of the CODa stereo windows). LVDOT_OUT_SCALE rescales colour and depth (and the CameraInfo K/P) after the stereo-depth step; 1.0 = previous behaviour.
OUT_SCALE = float(os.environ.get('LVDOT_OUT_SCALE', '1.0'))
sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=96, blockSize=5, P1=8 * 25, P2=32 * 25, uniquenessRatio=10, speckleWindowSize=100,
                             speckleRange=2, disp12MaxDiff=1, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)


def hdr(h, frame):
    return Header(seq=0, stamp=Time(sec=h.stamp.sec, nanosec=h.stamp.nanosec), frame_id=frame)


def info(m, frame):
    sx, sy = round(m.width * OUT_SCALE) / m.width, round(m.height * OUT_SCALE) / m.height
    Ks = np.asarray(m.k, np.float64).copy(); Ks[[0, 2]] *= sx; Ks[[4, 5]] *= sy
    Ps = np.asarray(m.p, np.float64).copy(); Ps[[0, 2, 3]] *= sx; Ps[[5, 6]] *= sy
    return CameraInfo(header=hdr(m.header, frame), height=round(m.height * OUT_SCALE), width=round(m.width * OUT_SCALE), distortion_model=m.distortion_model, D=np.asarray(m.d, np.float64),
                      K=Ks, R=np.asarray(m.r, np.float64), P=Ps, binning_x=m.binning_x, binning_y=m.binning_y,
                      roi=RegionOfInterest(x_offset=0, y_offset=0, height=0, width=0, do_rectify=False))


n_pairs = 0
with Writer(out) as w, Reader(tmp) as r:
    conns = {}
    for c in r.connections:  # copy the converted LiDAR + odometry messages unchanged
        conns[c.id] = w.add_connection(c.topic, c.msgtype, typestore=ts1)
    for c, t, raw in r.messages():
        w.write(conns[c.id], t, raw)
    cc = w.add_connection('/front_camera/camera/color/image_raw', 'sensor_msgs/msg/Image', typestore=ts1)
    cci = w.add_connection('/front_camera/camera/color/camera_info', 'sensor_msgs/msg/CameraInfo', typestore=ts1)
    cd = w.add_connection('/front_camera/camera/depth/image_rect_raw', 'sensor_msgs/msg/Image', typestore=ts1)
    cdi = w.add_connection('/front_camera/camera/depth/camera_info', 'sensor_msgs/msg/CameraInfo', typestore=ts1)
    left, right, K, B, linfo = {}, {}, None, None, None
    with AnyReader([Path(f'{win}_stereo')]) as rd:
        for c, t, raw in rd.messages():
            m = rd.deserialize(raw, c.msgtype)
            key = (m.header.stamp.sec, m.header.stamp.nanosec) if hasattr(m, 'header') else None
            if c.topic.endswith('camera/color/camera_info'):
                linfo = m; K = np.array(m.k).reshape(3, 3)
            elif c.topic.endswith('right/camera_info'):
                B = -m.p[3] / m.p[0] if m.p[0] > 0 and m.p[3] != 0 else B
            elif c.topic.endswith('camera/color/image_raw'):
                left[key] = (t, m)
            elif c.topic.endswith('right/image_raw'):
                right[key] = (t, m)
            if key in left and key in right and K is not None and B and linfo is not None:
                t, lm = left.pop(key); _, rm = right.pop(key)
                L = np.frombuffer(lm.data, np.uint8).reshape(lm.height, lm.width, -1)
                G = cv2.cvtColor(L, cv2.COLOR_RGB2GRAY) if L.shape[2] == 3 else L[:, :, 0]
                R = np.frombuffer(rm.data, np.uint8).reshape(rm.height, rm.width)
                Ls = cv2.resize(G, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA)
                Rs = cv2.resize(R, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_AREA)
                disp = sgbm.compute(Ls, Rs).astype(np.float32) / 16.0
                disp = cv2.resize(disp, (lm.width, lm.height), interpolation=cv2.INTER_NEAREST) / SCALE
                depth = np.zeros_like(disp); ok = disp > 0.5
                depth[ok] = K[0, 0] * B / disp[ok]
                depth[(depth > MAXD) | ~np.isfinite(depth)] = 0.0
                OH, OW = round(lm.height * OUT_SCALE), round(lm.width * OUT_SCALE)
                if OUT_SCALE != 1.0:
                    depth = cv2.resize(depth, (OW, OH), interpolation=cv2.INTER_NEAREST)
                    Lo = cv2.resize(L, (OW, OH), interpolation=cv2.INTER_AREA)
                else:
                    Lo = L
                dm = Image(header=hdr(lm.header, 'front_camera_depth_optical_frame'), height=OH, width=OW, encoding='16UC1', is_bigendian=0,
                           step=OW * 2, data=np.frombuffer((depth * 1000.0).astype(np.uint16).tobytes(), np.uint8))
                cm = Image(header=hdr(lm.header, 'front_camera_color_optical_frame'), height=OH, width=OW, encoding=lm.encoding, is_bigendian=0,
                           step=OW * Lo.shape[2], data=np.frombuffer(np.ascontiguousarray(Lo).tobytes(), np.uint8))
                tt = t
                w.write(cc, tt, ts1.serialize_ros1(cm, 'sensor_msgs/msg/Image'))
                w.write(cci, tt, ts1.serialize_ros1(info(linfo, 'front_camera_color_optical_frame'), 'sensor_msgs/msg/CameraInfo'))
                w.write(cd, tt, ts1.serialize_ros1(dm, 'sensor_msgs/msg/Image'))
                w.write(cdi, tt, ts1.serialize_ros1(info(linfo, 'front_camera_depth_optical_frame'), 'sensor_msgs/msg/CameraInfo'))
                n_pairs += 1
tmp.unlink()
print(out, n_pairs, 'stereo pairs ->', n_pairs, 'RGB-D frames')
