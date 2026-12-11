#!/usr/bin/env python3
"""D8 interface adaptation (LV-DOT CODa rerun, faithful input): set pose.pose.position.z of every /odometry/filtered message of a LV-DOT input bag (ROS1) to 0.
LV-DOT crops the clouds to ground_height <= z <= roof_height (0.2..2.0 m) in ABSOLUTE odom z (upstream dynamicDetector.cpp); the CODa window odometry is not re-zeroed
(odom z drifts over metres), so the crop must be relative to the ground below the robot (base_link is on the ground; the parameter files use the upstream 0.2/2.0).
Only this one field is changed; every other message and field is copied byte for byte. Scoring is planar: unaffected.
usage: zero_odom_z.py <in.bag> <out.bag>     prints: odom messages, z min / max / mean BEFORE (all set to 0 in the output)"""
import sys
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Reader, Writer
from rosbags.typesys import Stores, get_typestore

src, dst = Path(sys.argv[1]), Path(sys.argv[2])
ts = get_typestore(Stores.ROS1_NOETIC)
dst.unlink(missing_ok=True)
zs = []
with Reader(src) as r, Writer(dst) as w:
    conns = {c.id: w.add_connection(c.topic, c.msgtype, typestore=ts) for c in r.connections}
    for c, t, raw in r.messages():
        if c.topic == '/odometry/filtered':
            m = ts.deserialize_ros1(raw, c.msgtype)
            zs.append(float(m.pose.pose.position.z))
            m.pose.pose.position.z = 0.0
            raw = bytes(ts.serialize_ros1(m, c.msgtype))
        w.write(conns[c.id], t, raw)
z = np.array(zs)
print(f'odom z zeroed: {len(z)} messages, before: min {z.min():.2f} max {z.max():.2f} mean {z.mean():.2f} m' if len(z) else 'NO /odometry/filtered MESSAGES')
