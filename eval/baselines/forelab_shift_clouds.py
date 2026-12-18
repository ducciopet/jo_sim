#!/usr/bin/env python3
"""ForeLab (18/12/2026) input adapter for Dynablox: in the ForeLab robot bag a scan is recorded ~1 ms after its header stamp,
while in the May-lab bags it arrived ~LAT ms later (driver latency). The ForeLab odometry is derived from the mocap and
published exactly at its stamps, so with ~1 ms the TF odom->base_link covering a scan stamp is never there when the scan
arrives and Dynablox (no TF wait) skips every scan. This rewrites only the RECORD time of /velodyne_points to
header stamp + LAT (May-lab median latency, measured by eval/scripts/forelab: see log), i.e. the arrival timing of the
May protocol. Messages, stamps and the method are unchanged.
usage: forelab_shift_clouds.py <in.bag> <out.bag> <lat_ms>"""
import sys
from rosbags.rosbag1 import Reader, Writer
from rosbags.typesys import Stores, get_typestore
from rosbags.highlevel import AnyReader
from pathlib import Path
src, dst, lat = sys.argv[1], sys.argv[2], int(float(sys.argv[3]) * 1e6)
ts = get_typestore(Stores.ROS1_NOETIC)
import heapq
n = 0
with AnyReader([Path(src)]) as ar, Writer(Path(dst)) as w:
    conns, heap = {}, []
    for k, (c, t, raw) in enumerate(ar.messages()):     # input in record-time order; a cloud only moves LATER
        while heap and heap[0][0] <= t:
            tt, _, cn, rr = heapq.heappop(heap); w.write(cn, tt, rr); n += 1
        if c.topic not in conns:
            md = c.msgdef.data if hasattr(c.msgdef, 'data') else c.msgdef
            conns[c.topic] = w.add_connection(c.topic, c.msgtype, msgdef=md, md5sum=c.digest)
        if c.topic == '/velodyne_points':
            m = ar.deserialize(raw, c.msgtype)
            t = max(t, m.header.stamp.sec * 10**9 + m.header.stamp.nanosec + lat)
        heapq.heappush(heap, (t, k, conns[c.topic], raw))
    while heap:
        tt, _, cn, rr = heapq.heappop(heap); w.write(cn, tt, rr); n += 1
print('wrote', dst, n, 'lat_ns', lat)
