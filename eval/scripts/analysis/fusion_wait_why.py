"""Scans whose fused boxes come out late: what was missing. usage: wait_why.py <bag>..."""
import sys,rosbag2_py as r,numpy as np
from rclpy.serialization import deserialize_message as d
from rosidl_runtime_py.utilities import get_message
for p in sys.argv[1:]:
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=p,storage_id=''),r.ConverterOptions('',''))
    T={t.name:t.type for t in R.get_all_topics_and_types()}
    K={'F':'fused/detections3d','L':'dbscan_detector/lidar/detections3d','lf':'front_camera/semantic_leaves','ls':'stereo_camera/semantic_leaves','cf':'sins/front_camera/depth/processed','cs':'sins/stereo_camera/depth/processed','rf':'/front_camera/camera/depth/camera_info','rs':'/stereo_camera/camera/depth/camera_info'}
    N={k:next((t for t in T if t.endswith(v) and (k in('rf','rs')or t.startswith('/sins'))),None) for k,v in K.items()}
    R.set_filter(r.StorageFilter(topics=[t for t in N.values() if t])); o={k:[] for k in N}; inv={v:k for k,v in N.items()}
    while R.has_next():
        t,x,c=R.read_next(); s=d(x,get_message(T[t])).header.stamp; o[inv[t]].append((s.sec+s.nanosec*1e-9,c*1e-9))
    o={k:np.array(v) if v else np.zeros((0,2)) for k,v in o.items()}
    print('==',p.split('/')[-1])
    for k in('cf','cs'):
        a=o[k]
        if len(a): q=1e3*(a[:,1]-a[:,0]); g=1e3*np.diff(a[:,0]); print('  %s own delay ms med %.0f p90 %.0f p99 %.0f | gap between stamps med %.0f p10 %.0f p90 %.0f'%(k,*np.percentile(q,[50,90,99]),*np.percentile(g,[50,10,90])))
    c={}; ex=[]
    lidar=dict(zip(o['L'][:,0].round(3),o['L'][:,1]))
    for s,t in o['F']:
        w=1e3*(t-lidar.get(round(s,3),np.nan))
        if not w>=45: continue
        why=[]
        for k in('lf','ls'):
            a=o[k]
            if not len(a): continue
            i=np.argmin(abs(a[:,0]-s))
            if abs(a[i,0]-s)>1e-3 or a[i,1]>=t-0.012: why.append(k+' late/absent')
        for k in('cf','cs'):
            a=o[k]
            if not len(a): continue
            b=a[a[:,1]<=t]; h=1e3*(b[-1,0]-s) if len(b) else -999
            nxt=a[a[:,0]>b[-1,0]+1e-6] if len(b) else a; n=1e3*(nxt[0,0]-s) if len(nxt) else 999
            raw=o['r'+k[1]]; rn=raw[(raw[:,0]>b[-1,0]+1e-3)&(raw[:,0]<=s+1e-3)] if len(b) else []
            if h<-15: why.append('%s newest here %.0f, next cloud %.0f, raw frames between %d'%(k,h,n,len(rn)))
        kk=' + '.join(x.split(' newest')[0]+(' none in between' if 'between 0' in x else ' raw exists' if 'raw' in x else '') for x in why) or 'none'
        c[kk]=c.get(kk,0)+1; ex.append((round(w),why))
    print('  late scans (fused >=45 ms after lidar boxes):',sum(c.values()),c)
    for e in ex[:6]: print('    ',e)
