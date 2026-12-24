"""How often the latest robot pose received differs from the scan one when the detections reach the tracker; recorded complete runs. usage (ROS container): tf_late.py <runs dir with BH/>"""
import sys, glob, os, rosbag2_py as r, numpy as np
from multiprocessing import Pool
from rclpy.serialization import deserialize_message as d
from tf2_msgs.msg import TFMessage
from vision_msgs.msg import Detection3DArray, Detection2DArray
F='/sins/dbscan_detector/fused/detections3d'; Y=['/yolo_seg_track/front_camera/detections','/yolo_seg_track/stereo_camera/detections']; TR='/sins/tracker/tracks'
st=lambda h:h.stamp.sec+h.stamp.nanosec/1e9
def one(p):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=p,storage_id=''),r.ConverterOptions('','')); R.set_filter(r.StorageFilter(topics=['/tf',F,TR]+Y))
    last=None; n=late=miss=0; dl=[]; seen=set(); ev=[]
    while R.has_next():
        t,x,c=R.read_next()
        if t=='/tf':
            for q in d(x,TFMessage).transforms:
                if q.child_frame_id=='base_link': last=st(q.header); seen.add(round(last,4))
        elif t==F:
            s=st(d(x,Detection3DArray).header); n+=1
            if round(s,4) not in seen: miss+=1
            if last is None or abs(last-s)>1e-4: late+=1; dl.append((last or 0)-s)
    return os.path.basename(p),n,late,miss
N=sys.argv[1]; L=sorted(glob.glob(N+'/BH/*_r*/*_coda*[0-9]'))
with Pool(10) as P: O=P.map(one,L,chunksize=1)
import collections; W=collections.defaultdict(list)
for b,n,l,m in O: W[b.split('coda')[1]].append((l,n,m))
for w,v in W.items(): print(w,' '.join('%d/%d'%(l,n) for l,n,m in v),'missing',sum(m for *_,m in v))
print('total',sum(o[2] for o in O),'of',sum(o[1] for o in O),'missing pose at stamp',sum(o[3] for o in O),'runs',len(O))
