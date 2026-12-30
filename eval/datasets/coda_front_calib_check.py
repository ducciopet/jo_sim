#!/usr/bin/env python3
"""Compare a corrected CODa window (coda_front_calib.py) with its source, message by message, in order. Only the two front camera_info and the
single /tf_static message may differ; everything else, stamps included, must be byte for byte equal. usage (ROS image): <source bag> <new bag>"""
import sys, rosbag2_py as rb
def rd(u):
    r = rb.SequentialReader(); r.open(rb.StorageOptions(uri=u, storage_id='mcap'), rb.ConverterOptions('', '')); return r
a, b = rd(sys.argv[1]), rd(sys.argv[2]); d, n = {}, 0
ty = lambda r: sorted((t.name, t.type) for t in r.get_all_topics_and_types()); assert ty(a) == ty(b), 'topics'
while a.has_next():
    assert b.has_next(), 'fewer messages'; x, y = a.read_next(), b.read_next(); n += 1
    assert x[0] == y[0] and x[2] == y[2], ('order or stamp', n, x[0], y[0])
    if x[1] != y[1]: d[x[0]] = d.get(x[0], 0) + 1
assert not b.has_next(), 'more messages'
ok = set(d) == {'/tf_static', '/front_camera/camera/color/camera_info', '/front_camera/camera/depth/camera_info'} and d['/tf_static'] == 1
print('OK' if ok else 'FAIL', sys.argv[2].split('/')[-1], 'messages', n, 'different', d); sys.exit(not ok)
