#!/usr/bin/env python3
"""Copy of a live recording in which the messages of one camera arrive a fixed time after their own stamp (29/12, Marina di Pisa: the images reached the bag ~150 ms late, SINS waits 50, so YOLO never counted).
Only the arrival time (log time) changes; contents and stamps are byte for byte the same. The other cameras' topics are left out. Messages are written in order of arrival.
usage (ROS container): retime_cameras.py <in bag> <out bag> <camera> <delay ms>"""
import heapq, sys, collections, rosbag2_py as r
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
src, out, cam, ms = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
R = r.SequentialReader(); R.open(r.StorageOptions(uri=src, storage_id=''), r.ConverterOptions('', '')); T = {t.name: t for t in R.get_all_topics_and_types()}
keep = [t for t in T if f'/{cam}/' in t or '_camera/' not in t]; print('left out:', sorted(set(T) - set(keep)))
R.set_filter(r.StorageFilter(topics=keep)); W = r.SequentialWriter(); W.open(r.StorageOptions(uri=out, storage_id='mcap'), r.ConverterOptions('', ''))
for t in keep: W.create_topic(T[t])
H = []; n = collections.Counter(); late = 0; k0 = 0; last = 0
def flush(until):
    global last, late
    while H and H[0][0] <= until:
        t, _, k, x = heapq.heappop(H); late += t < last; last = max(last, t); W.write(k, x, t)
cls = {t: get_message(T[t].type) for t in keep if f'/{cam}/' in t}; start = None
while R.has_next():
    k, x, t = R.read_next(); start = start or t; ta = t
    if k in cls:
        h = getattr(de(x, cls[k]), 'header', None)
        if h is not None and h.stamp.sec: ta = max(start, h.stamp.sec * 10**9 + h.stamp.nanosec + int(ms * 1e6))
        if abs(ta - t) > 5e9: ta = t      # latched messages with an old stamp stay where they were
    k0 += 1; n[k] += 1; heapq.heappush(H, (ta, k0, k, x)); flush(t - int(3e9))
flush(1 << 62); del W; print('messages', sum(n.values()), 'written out of order', late); [print(' ', k, v) for k, v in sorted(n.items())]
