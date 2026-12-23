"""rule applied in Python on the OFF replay == ON replay? + raw tracks identical"""
import sys,os,glob
D=sys.argv[1]; sys.argv=['x','-','-']; sys.path[:0]=['eval','eval/scripts/analysis']
from vehicle_box_live2 import read
from harness.ros_io import stamp_ns,load_track_classes
def pub(b): return {stamp_ns(m.header):[(o.track_id,round(o.pose.position.x,2),round(o.pose.position.y,2),max(o.size.x,o.size.y),o.status) for o in m.obstacles] for m in read(b,'/perception/tracked_dynamic_obstacles')}
def raw(b): return {stamp_ns(m.header):[(d.id,round(d.bbox.center.position.x,2),d.results[0].hypothesis.class_id) for d in m.detections] for m in read(b,'/sins/tracker/tracks')}
for a in sorted(glob.glob(D+'/ON/*/')):
    n=os.path.basename(a[:-1]); b=D+'/OFF/'+n; A,B=pub(a),pub(b); cl=load_track_classes(b); L={}; drop=0; T=sorted(set(A)&set(B)); bad=0; rows=0; exp_missing=0
    for t in sorted(B):
        k=[]
        for o in B[t]:
            L[o[0]]=max(L.get(o[0],0),o[3])
            if o[4]!=1 and cl.get((t,o[0]),'') in('car','truck','bus') and L[o[0]]<1.0: drop+=1; continue
            k.append(o)
        if t in A: rows+=len(k); bad+=len(set(k)^set(A[t]))
    ra,rb=raw(a),raw(b); print(n,'scans',len(T),'rows',rows,'dropped by rule',drop,'OFF-ON rows',sum(map(len,B.values()))-sum(map(len,A.values())),'mismatched rows',bad,'| raw scans differing',sum(ra[t]!=rb[t] for t in set(ra)&set(rb)),'of',len(set(ra)&set(rb)))
