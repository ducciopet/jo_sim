"""Age of the published boxes and tracks (receive time - stamp), mean p90 max, per bag. usage (ROS container): box_age.py <bag> ..."""
import sys,rosbag2_py as r,numpy as np
from rclpy.serialization import deserialize_message as d
from vision_msgs.msg import Detection3DArray
for p in sys.argv[1:]:
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=p,storage_id=''),r.ConverterOptions('','')); o={}
    R.set_filter(r.StorageFilter(topics=['/sins/dbscan_detector/fused/detections3d','/sins/tracker/tracks']))
    while R.has_next():
        t,x,c=R.read_next(); s=d(x,Detection3DArray).header.stamp; o.setdefault(t.split('/')[-1],[]).append((c-s.sec*10**9-s.nanosec)/1e6)
    print(p[3:],' '.join('%s mean %.1f p90 %.0f max %.0f'%(k,np.mean(v),np.percentile(v,90),max(v)) for k,v in o.items()))
