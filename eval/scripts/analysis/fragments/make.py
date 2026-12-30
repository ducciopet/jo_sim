"""Input of a tracker-only replay: one run (SC), five streams of boxes. usage: make.py <SB run> <SC run> <window bag> <gt json> <out>"""
import json,sys,numpy as np,rosbag2_py as r
from rclpy.serialization import deserialize_message as des, serialize_message as ser
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import PointCloud2, PointField
SB,SC,WIN,GT,OUT=sys.argv[1:6]; F='/sins/dbscan_detector/fused/detections3d'; LATE=60_000_000; Dt=get_message('vision_msgs/msg/Detection3DArray'); Ot=get_message('nav_msgs/msg/Odometry')
KEEP=['/tf','/tf_static','/odometry/filtered','/yolo_seg_track/front_camera/detections','/yolo_seg_track/stereo_camera/detections']
def reader(b,t):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=b,storage_id=''),r.ConverterOptions('','')); T=R.get_all_topics_and_types(); R.set_filter(r.StorageFilter(topics=t)); return R,T
ns=lambda s:s.sec*10**9+s.nanosec
def rot(q): x,y,z,w=q.x,q.y,q.z,q.w; return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
B={}; R,_=reader(SB,[F])
while R.has_next(): m=des(R.read_next()[1],Dt); B[ns(m.header.stamp)]=m
R,T=reader(SC,KEEP+[F]); W=r.SequentialWriter(); W.open(r.StorageOptions(uri=OUT,storage_id='mcap'),r.ConverterOptions('','')); ARM=['none','all','far','near','cut']; D={}; O={}
for t in T:
    if t.name in KEEP: W.create_topic(t)
    if t.name==F: q=t.offered_qos_profiles
n=900
for a in ARM:
    for k,ty in (('det','vision_msgs/msg/Detection3DArray'),('pts','sensor_msgs/msg/PointCloud2')): n+=1; W.create_topic(r.TopicMetadata(id=n,name=f'/in_{a}/{k}',type=ty,serialization_format='cdr',offered_qos_profiles=q))
cnt=dict(small=0,near=0,far=0); p=lambda d:np.array([d.bbox.center.position.x,d.bbox.center.position.y])
while R.has_next():
    a,b,c=R.read_next()
    if a==F:
        m=des(b,Dt); t=ns(m.header.stamp); sm=[d.bbox.size.x*d.bbox.size.y*d.bbox.size.z<.02 for d in m.detections]; big=[p(d) for d,s in zip(m.detections,sm) if not s]
        nr=[s and any(np.hypot(*(p(d)-g))<.6 for g in big) for d,s in zip(m.detections,sm)]; cnt['small']+=sum(sm); cnt['near']+=sum(nr); cnt['far']+=sum(sm)-sum(nr)
        def cut(f): x=Dt(); x.header=m.header; x.detections=[d for i,d in enumerate(m.detections) if f(i)]; return x
        D[t]=(dict(none=B.get(t,cut(lambda i:not sm[i])),all=m,far=cut(lambda i:not nr[i]),near=cut(lambda i:not sm[i] or nr[i]),cut=cut(lambda i:not sm[i])),c)
        for k,x in D[t][0].items(): W.write(f'/in_{k}/det',ser(x),c+LATE)
        continue
    if a=='/odometry/filtered': m=des(b,Ot); u=m.pose.pose; M=np.eye(4); M[:3,:3]=rot(u.orientation); M[:3,3]=[u.position.x,u.position.y,u.position.z]; O[ns(m.header.stamp)]=M
    W.write(a,b,c)
G=np.array(json.load(open(GT))['T_base_velodyne']); ot=np.array(sorted(O)); V,_=reader(WIN,['/velodyne_points'])
while V.has_next():
    a,b,c=V.read_next(); m=des(b,PointCloud2); t=ns(m.header.stamp)
    if t not in D: continue
    off={f.name:f.offset for f in m.fields}; u=np.frombuffer(bytes(m.data),np.uint8).reshape(-1,m.point_step); P=np.stack([u[:,off[k]:off[k]+4].copy().view(np.float32).ravel() for k in 'xyz'],1).astype(float); P=P[np.isfinite(P).all(1)]; P=P[np.linalg.norm(P,axis=1)>.8]
    X=O[int(ot[np.argmin(np.abs(ot-t))])]@G; P=P@X[:3,:3].T+X[:3,3]
    for arm,d in D[t][0].items():
        L=[]
        for k,q in enumerate(d.detections):
            o,z,s=q.bbox.center.position,q.bbox.center.orientation,q.bbox.size; yaw=np.arctan2(2*(z.w*z.z+z.x*z.y),1-2*(z.y**2+z.z**2)); c0,s0=np.cos(yaw),np.sin(yaw); x,y=P[:,0]-o.x,P[:,1]-o.y
            i=P[(np.abs(c0*x+s0*y)<=s.x/2+.03)&(np.abs(-s0*x+c0*y)<=s.y/2+.03)&(np.abs(P[:,2]-o.z)<=s.z/2+.03)]; N=len(i); i=i[::N//150] if N>500 else i; e=np.zeros(len(i),[('x','f4'),('y','f4'),('z','f4'),('i','u4'),('n','u4')]); e['x'],e['y'],e['z']=i.T; e['i']=k; e['n']=N; L.append(e)
        e=np.concatenate(L) if L else np.zeros(0,'V20'); o=PointCloud2(); o.header=d.header; o.height=1; o.width=len(e); o.point_step=20; o.row_step=20*len(e); o.is_dense=True; o.fields=[PointField(name=k,offset=4*j,datatype=7 if j<3 else 6,count=1) for j,k in enumerate(('x','y','z','det_idx','n'))]; o.data=e.tobytes(); W.write(f'/in_{arm}/pts',ser(o),D[t][1]+LATE-5_000_000)
print(WIN.split('/')[-1],'scans',len(D),cnt)
