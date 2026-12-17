#!/usr/bin/env python3
"""ForeLab robot bag -> reduced local copy with only the topics the compared methods read (17/12/2026).
The robot mcap has no message index (punk note, 17/12), so a filtered read still scans the whole 31 GB over the NAS: do
it once, keep the reduced copy on the LOQ. Messages are copied byte for byte (CDR) with their original log time and
QoS (tf_static stays transient-local). Front camera only (SINS front camera, May-lab protocol, paper "1 RGB-D").
usage: forelab_reduce.py <robot bag dir> <out dir>"""
import sys
from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import StoragePlugin, Writer
from rosbags.typesys import Stores, get_typestore

TS = get_typestore(Stores.ROS2_HUMBLE)
KEEP = ['/velodyne_points', '/imu/data', '/tf_static', '/robot_description',
        '/front_camera/camera/color/image_raw/compressed', '/front_camera/camera/color/camera_info',
        '/front_camera/camera/aligned_depth_to_color/image_raw/compressedDepth',
        '/front_camera/camera/aligned_depth_to_color/camera_info',
        '/front_camera/camera/depth/image_rect_raw/compressedDepth', '/front_camera/camera/depth/camera_info']


def main():
    src, out = Path(sys.argv[1]), Path(sys.argv[2])
    if out.exists():
        raise SystemExit(f'{out} exists')
    n = {}
    with AnyReader([src], default_typestore=TS) as r, Writer(out, version=8, storage_plugin=StoragePlugin.MCAP) as w:
        cs = [c for c in r.connections if c.topic in KEEP]
        wc = {}
        for c in cs:
            qos = list(getattr(c.ext, 'offered_qos_profiles', ()) or ())
            wc[c.id] = w.add_connection(c.topic, c.msgtype, typestore=TS, offered_qos_profiles=qos)
        for c, t, raw in r.messages(cs):
            w.write(wc[c.id], t, raw)
            n[c.topic] = n.get(c.topic, 0) + 1
    for k in KEEP:
        print(f'{k:70s} {n.get(k, 0)}')


if __name__ == '__main__':
    main()
