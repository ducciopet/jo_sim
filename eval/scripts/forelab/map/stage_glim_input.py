#!/usr/bin/env python3
"""ForeLab map experiment (20/12): the corrected robot bag (tf_static rewritten, calib_18dec.md) filtered to the 3 topics
GLIM reads (/velodyne_points, /imu/data, /tf_static), as run_map_v2.sh stages the lab inputs. Also prints the ForeLab
LiDAR-IMU transform (velodyne <- imu_link from the corrected tf_static) for GLIM's T_lidar_imu.
usage: stage_glim_input.py <src bag dir> <dst bag dir>"""
import sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Writer, StoragePlugin
from rosbags.typesys import Stores, get_typestore
from scipy.spatial.transform import Rotation as R
src, dst = Path(sys.argv[1]), Path(sys.argv[2])
TOP = ('/velodyne_points', '/imu/data', '/tf_static')
ts = get_typestore(Stores.ROS2_JAZZY)
tfs = {}
with AnyReader([src], default_typestore=ts) as r:
    cons = [c for c in r.connections if c.topic in TOP]
    with Writer(dst, version=8, storage_plugin=StoragePlugin.MCAP) as w:
        out = {c.id: w.add_connection(c.topic, c.msgtype, typestore=r.typestore, serialization_format='cdr',
                                      offered_qos_profiles=getattr(c.ext, 'offered_qos_profiles', [])) for c in cons}
        for c, t, raw in r.messages(cons):
            if c.topic == '/tf_static':
                for tr in r.deserialize(raw, c.msgtype).transforms:
                    T = np.eye(4)
                    q, p = tr.transform.rotation, tr.transform.translation
                    T[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
                    T[:3, 3] = [p.x, p.y, p.z]
                    tfs[tr.child_frame_id] = (tr.header.frame_id, T)
            w.write(out[c.id], t, raw)


def chain(f):
    M = np.eye(4)
    while f != 'base_link':
        p, T = tfs[f]
        M, f = T @ M, p
    return M


T = np.linalg.inv(chain('velodyne')) @ chain('imu_link')
q = R.from_matrix(T[:3, :3]).as_quat()
print('T_lidar_imu', ' '.join(f'{v:.6f}' for v in [*T[:3, 3], *q]))
