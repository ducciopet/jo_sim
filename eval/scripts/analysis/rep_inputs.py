"""Per window, same arm, reps 1-3: how equal are the inputs of the tracker? share of scans with identical detections3d, YOLO images per camera seen in one rep and not in the other, tracker published boxes identical"""
import sys, glob, os, hashlib, itertools, collections, rosbag2_py as r, numpy as np
from multiprocessing import Pool
from rclpy.serialization import deserialize_message as d
from rosidl_runtime_py.utilities import get_message as g
F='/sins/dbscan_detector/fused/detections3d'; Y=['/yolo_seg_track/front_camera/detections','/yolo_seg_track/stereo_camera/detections']; O='/perception/tracked_dynamic_obstacles'
st=lambda h:h.stamp.sec*10**9+h.stamp.nanosec
def one(p):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=p,storage_id=''),r.ConverterOptions('','')); T={t.name:g(t.type) for t in R.get_all_topics_and_types()}; R.set_filter(r.StorageFilter(topics=[F,O]+Y)); D=collections.defaultdict(dict)
    while R.has_next():
        t,x,c=R.read_next(); m=d(x,T[t]); s=st(m.header)
        if t==F: D['n'][s]=sorted((round(q.bbox.center.position.x,2),round(q.bbox.center.position.y,2),round(q.bbox.size.x,2)) for q in m.detections); D['cls'][s]=sorted((round(q.bbox.center.position.x,1),round(q.bbox.center.position.y,1),q.results[0].hypothesis.class_id) for q in m.detections if q.results and q.results[0].hypothesis.class_id)
        elif t in Y: D[t][s]=(c/1e9-s/1e9,sorted((round(q.bbox.center.position.x),round(q.bbox.center.position.y),q.results[0].hypothesis.class_id if q.results else '') for q in m.detections))
        else: D['o'][s]=len(m.obstacles) if hasattr(m,'obstacles') else 0
    return p,dict(D)
N=sys.argv[1]; P_=sorted(glob.glob(N+'/BH/*_r*/*_coda*[0-9]'))
with Pool(10) as P: A=dict(P.map(one,P_,chunksize=1))
W=collections.defaultdict(list)
for p in P_: W[p.split('coda')[-1]].append(A[p])
print('window | scans with identical boxes | boxes not in the other rep % | scans with identical classified boxes | front YOLO images only in one rep % | same image different result % | stereo same two')
for w,v in W.items():
    a=[[] for _ in range(8)]
    for x,y in itertools.combinations(v,2):
        k=set(x['n'])&set(y['n']); a[0].append(np.mean([x['n'][t]==y['n'][t] for t in k])); u=sum(len(set(x['n'][t])^set(y['n'][t])) for t in k); z=sum(len(x['n'][t])+len(y['n'][t]) for t in k); a[1].append(u/z); a[2].append(np.mean([x['cls'][t]==y['cls'][t] for t in k]))
        for i,q in enumerate(Y):
            X,Z=x.get(q,{}),y.get(q,{})
            if not X or not Z: continue
            c=set(X)&set(Z); a[3+2*i].append(len(set(X)^set(Z))/len(set(X)|set(Z))); a[4+2*i].append(np.mean([X[t][1]!=Z[t][1] for t in c]))
    print(f'{w:6}',' '.join('%6.1f'%(100*np.mean(q)) if q else '   -- ' for q in a[:7]))
