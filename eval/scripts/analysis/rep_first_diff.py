"""Same window, repeated runs: first scan whose detection boxes differ, equal share per tenth of the run. usage (ROS container with jo_msgs): rep_first_diff.py <runs dir with BH/> <window>..."""
import sys, glob, os, itertools, rosbag2_py as r, numpy as np
from rclpy.serialization import deserialize_message as d
from rosidl_runtime_py.utilities import get_message as g
from multiprocessing import Pool
F='/sins/dbscan_detector/fused/detections3d'
def one(p):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=p,storage_id=''),r.ConverterOptions('','')); T={t.name:g(t.type) for t in R.get_all_topics_and_types()}; R.set_filter(r.StorageFilter(topics=[F])); D={}
    while R.has_next():
        t,x,c=R.read_next(); m=d(x,T[t]); D[m.header.stamp.sec*10**9+m.header.stamp.nanosec]=sorted((round(q.bbox.center.position.x,3),round(q.bbox.center.position.y,3),round(q.bbox.center.position.z,3),round(q.bbox.size.x,3),round(q.bbox.size.y,3),round(q.bbox.size.z,3)) for q in m.detections)
    return p,D
N=sys.argv[1]; L=[p for w in sys.argv[2:] for p in sorted(glob.glob(f'{N}/BH/{w}_r*/*_coda*[0-9]'))]
with Pool(10) as P: A=dict(P.map(one,L,chunksize=1))
for w in sys.argv[2:]:
    v=[A[p] for p in sorted(glob.glob(f'{N}/BH/{w}_r*/*_coda*[0-9]'))]; U=sorted(set().union(*v)); print('==',w,'first scans',[U.index(min(x)) for x in v],'n',[len(x) for x in v])
    for (i,x),(j,y) in itertools.combinations(enumerate(v,1),2):
        k=sorted(set(x)&set(y)); e=np.array([x[t]==y[t] for t in k]); f=np.flatnonzero(~e)
        print(f'r{i} r{j} equal {e.mean():.3f} first different scan',f[0] if len(f) else None,'last equal',np.flatnonzero(e)[-1] if e.any() else None,'| per tenth',' '.join('%.1f'%q.mean() for q in np.array_split(e,10)))
        if len(f):
            t=k[f[0]]; a,b=set(x[t]),set(y[t]); print('    n',len(a),len(b),'only A',sorted(a-b)[:3],'only B',sorted(b-a)[:3])
