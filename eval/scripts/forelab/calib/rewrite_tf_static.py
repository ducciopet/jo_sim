#!/usr/bin/env python3
"""ForeLab calibrated robot bag (18/12/2026): copy of the reduced ROS2 bag (mcap) with /tf_static corrected:
base_link -> velodyne and base_link -> front_camera_link replaced by extrinsics_forelab.json (every other transform, topic,
stamp and QoS unchanged). Input for the SINS reruns (SINS reads the robot TF from the bag).
usage: rewrite_tf_static.py <src bag dir> <dst bag dir> [seconds, test only]"""
import json, sys
from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Writer, StoragePlugin
from rosbags.typesys import Stores, get_typestore
J = Path(__file__).resolve().parents[4]
E = json.load(open(J / 'eval/results/forelab/extrinsics_forelab.json'))
NEW = {'velodyne': E['base_link__velodyne'], 'front_camera_link': E['base_link__front_camera_link']}
src, dst = Path(sys.argv[1]), Path(sys.argv[2]); lim = float(sys.argv[3]) if len(sys.argv) > 3 else None   # [s] test only
ts = get_typestore(Stores.ROS2_JAZZY)
n_tf = 0
with AnyReader([src], default_typestore=ts) as r:
    w = Writer(dst, version=8, storage_plugin=StoragePlugin.MCAP)
    with w:
        con = {}
        for c in r.connections:
            con[c.id] = w.add_connection(c.topic, c.msgtype, typestore=r.typestore, serialization_format='cdr',
                                         offered_qos_profiles=getattr(c.ext, 'offered_qos_profiles', []))
        for c, t, raw in r.messages():
            if lim is not None and t > r.start_time + lim * 1e9: break
            if c.topic == '/tf_static':
                m = r.deserialize(raw, c.msgtype)
                for tr in m.transforms:
                    if tr.child_frame_id in NEW:
                        assert tr.header.frame_id == 'base_link', tr.header.frame_id
                        e = NEW[tr.child_frame_id]; p, q = tr.transform.translation, tr.transform.rotation
                        p.x, p.y, p.z = e['xyz']; q.x, q.y, q.z, q.w = e['quat_xyzw']; n_tf += 1
                raw = r.typestore.serialize_cdr(m, c.msgtype)
            w.write(con[c.id], t, raw)
print('wrote', dst, 'tf_static transforms replaced', n_tf)
