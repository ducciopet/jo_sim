#!/usr/bin/env python3
"""End-to-end latency of a ROS1 baseline output bag (1/12): record time (sim clock of rosbag play --clock, as for SINS:
rec - stamp) minus the header stamp of the input scan carried by the output. MarkerArray: the newest marker stamp.
usage: ros1_latency.py <bag> <topic> [n_input_scans] -> prints/returns json {n, median, p90, max, drop}"""
import json, sys
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
bag, topic = sys.argv[1], sys.argv[2]
n_in = int(sys.argv[3]) if len(sys.argv) > 3 else None
lat = []
with AnyReader([Path(bag)]) as r:
    cs = [c for c in r.connections if c.topic == topic]
    for c, t, raw in r.messages(cs):
        m = r.deserialize(raw, c.msgtype)
        if hasattr(m, 'header'):
            st = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec]
        else:
            st = [x.header.stamp.sec * 10**9 + x.header.stamp.nanosec for x in getattr(m, 'markers', [])]
        st = [s for s in st if s > 0]
        if st:
            lat.append((t - max(st)) / 1e6)
a = np.array(lat)
res = dict(n=len(a), median=round(float(np.median(a)), 1), p90=round(float(np.percentile(a, 90)), 1),
           max=round(float(a.max()), 1), over100=round(float((a > 100).mean()), 3))
if n_in:
    res['drop'] = round(1 - len(a) / n_in, 3)
print(json.dumps(res))
