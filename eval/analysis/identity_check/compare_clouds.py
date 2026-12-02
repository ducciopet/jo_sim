#!/usr/bin/env python3
"""Compare one PointCloud2 topic between two recorded runs, scan by scan (matched on header stamp).
Run in the container: python3 compare_clouds.py <bagA> <bagB> [topic]. Prints JSON."""
import sys, json, hashlib
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
def load(path, topic):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    out = {}
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, PointCloud2)
        out[(m.header.stamp.sec, m.header.stamp.nanosec)] = (m.width * m.height, hashlib.md5(bytes(m.data)).hexdigest())
    return out
a, b = sys.argv[1], sys.argv[2]; t = sys.argv[3] if len(sys.argv) > 3 else '/sins/lidar/processed'
A, B = load(a, t), load(b, t); common = sorted(set(A) & set(B))
same = sum(A[k] == B[k] for k in common)
diff_n = [abs(A[k][0] - B[k][0]) for k in common if A[k] != B[k]]
print(json.dumps(dict(topic=t, scans_a=len(A), scans_b=len(B), common=len(common), identical=same,
    differing=len(common) - same, max_point_count_diff=max(diff_n) if diff_n else 0)))
