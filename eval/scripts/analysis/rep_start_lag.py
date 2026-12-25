import re,sys,itertools,numpy as np,rosbag2_py as r
from pathlib import Path
from multiprocessing import Pool
from rclpy.serialization import deserialize_message as d
from vision_msgs.msg import Detection3DArray
B=Path.home()/'datasets_SINS/derived/sins_final/dev/free15_aw/coda'; F='/sins/dbscan_detector/fused/detections3d'
def one(a):
    w,k=a; D=B/f'BH/{w}_r{k}'; L=next(p for p in D.iterdir() if p.name.endswith('_logs')); t=(L/'det.log').read_text(errors='replace')
    f=lambda s:[float(x) for x in re.findall(r'\[INFO\] \[([\d.]+)\] \[preprocessing_node\]: '+s,t)]
    li=f('lidar timing'); out={}
    for c in ('front_camera','stereo_camera'):
        q=f(r'\['+c+r'\] camera timing')
        # frames missing when the camera has done 50 = scans seen meanwhile - 50 (0.1 s each; the frame is ready ~0.05-0.1 s after its scan)
        out[c]=[(q[i]-li[i])*10 for i in range(min(len(q),len(li)))] if q else []
    b=next(p for p in D.iterdir() if p.is_dir() and not p.name.endswith('_logs')); R=r.SequentialReader(); R.open(r.StorageOptions(uri=str(b),storage_id=''),r.ConverterOptions('','')); R.set_filter(r.StorageFilter(topics=[F])); X={}
    while R.has_next():
        _,x,_=R.read_next(); m=d(x,Detection3DArray); X[m.header.stamp.sec*10**9+m.header.stamp.nanosec]=sorted((round(q.bbox.center.position.x,2),round(q.bbox.center.position.y,2),round(q.bbox.size.x,2)) for q in m.detections)
    return a,out,X
W='w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1 2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
with Pool(9) as P: A={a:(o,x) for a,o,x in P.map(one,[(w,k) for w in W for k in (1,2,3)],chunksize=1)}
print('window | lag of the 50th, 100th.. camera frame behind the scan, in scans (r1 r2 r3) | identical boxes r1r2 r1r3 r2r3 %')
for w in W:
    s=[]
    for c in ('front_camera','stereo_camera'):
        if A[w,1][0][c]: s.append(c[:3]+' '+' '.join('['+' '.join('%.1f'%z for z in A[w,k][0][c][:6])+']' for k in (1,2,3)))
    e=[]
    for a,b in ((1,2),(1,3),(2,3)):
        x,y=A[w,a][1],A[w,b][1]; T=sorted(set(x)&set(y)); q=[x[t]==y[t] for t in T]; e.append('%3.0f(%s)'%(100*np.mean(q),q.index(False) if False in q else '-'))
    print(f'{w:6}',' | '.join(s),'|',' '.join(e))
