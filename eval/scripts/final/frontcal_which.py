#!/usr/bin/env python3
"""Which front-camera calibration did a SINS run really receive? Read from the /tf_static it recorded: new | old | unknown. usage: <run bag dir>"""
import sys, numpy as np; from pathlib import Path; from rosbags.highlevel import AnyReader; from rosbags.typesys import Stores, get_typestore
P = {'new': (0.031137, 0.03778, -0.208471)}; got = set()
with AnyReader([Path(sys.argv[1])], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
    for c, t, raw in r.messages([c for c in r.connections if c.topic == '/tf_static']):
        for a in r.deserialize(raw, c.msgtype).transforms:
            if a.child_frame_id == 'front_camera_depth_optical_frame': p = a.transform.translation; got.add('new' if np.allclose((p.x, p.y, p.z), P['new'], atol=1e-5) else 'old')
print(got.pop() if len(got) == 1 else 'unknown')
