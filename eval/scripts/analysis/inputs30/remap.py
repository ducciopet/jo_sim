"""boxes, points and poses of a replay input moved from the poses in use to the corrected ones. usage: remap.py <window> <arm> <in bag> <window bag> <stereo bag> <out>"""
import sys,numpy as np,rosbag2_py as r; from rclpy.serialization import deserialize_message as de,serialize_message as ser; from vision_msgs.msg import Detection3DArray; from sensor_msgs.msg import PointCloud2; from nav_msgs.msg import Odometry; from tf2_msgs.msg import TFMessage
class Ro:
    def __init__(s,q): s.q=np.asarray(q,float)/np.linalg.norm(q)
    from_quat=classmethod(lambda c,q:c(q))
    def as_quat(s): return s.q
    def inv(s): return Ro(s.q*[-1,-1,-1,1])
    def __mul__(a,b): x,y,z,w=a.q; X,Y,Z,W=b.q; return Ro([w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z])
    def apply(s,v): x,y,z,w=s.q; R=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]); return np.asarray(v,float)@R.T
w,arm,IN,WB,SB,OUT=sys.argv[1:7]; Z=np.load(__import__('os').environ['SINS_SCRATCH']+f'/pose/{w}.npz'); tt,A,N=Z['t'],Z['A'],Z[arm]; ns=lambda s:s.sec*10**9+s.nanosec
def pose(P,t):
    k=int(np.argmin(np.abs(tt-t))); assert abs(int(tt[k])-t)<2e6,(t,tt[k]); return P[k,:3],Ro.from_quat(P[k,3:])
def mv(t): pa,ra=pose(A,t); pn,rn=pose(N,t); D=rn*ra.inv(); return D,pn-D.apply(pa)
W=r.SequentialWriter(); W.open(r.StorageOptions(uri=OUT,storage_id='mcap'),r.ConverterOptions('','')); n=0; seen=set()
for b,keep in ((IN,lambda k:k in('/in_none/det','/in_none/pts','/tf','/tf_static','/odometry/filtered') or k.startswith('/yolo')),(WB,lambda k:k.endswith('color/camera_info')),(SB,lambda k:k.endswith('/camera/color/camera_info') or k=='/tf_static')):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=b,storage_id=''),r.ConverterOptions('',''))
    for t in R.get_all_topics_and_types():
        if keep(t.name) and t.name not in seen: n+=1; seen.add(t.name); W.create_topic(r.TopicMetadata(id=n,name=t.name,type=t.type,serialization_format='cdr',offered_qos_profiles=t.offered_qos_profiles))
    while R.has_next():
        k,x,a=R.read_next()
        if not keep(k): continue
        if k=='/in_none/det':
            m=de(x,Detection3DArray); D,s=mv(ns(m.header.stamp))
            for d in m.detections: p=d.bbox.center.position; o=d.bbox.center.orientation; p.x,p.y,p.z=map(float,D.apply([p.x,p.y,p.z])+s); o.x,o.y,o.z,o.w=map(float,(D*Ro.from_quat([o.x,o.y,o.z,o.w])).as_quat())
            x=ser(m)
        elif k=='/in_none/pts':
            m=de(x,PointCloud2); D,s=mv(ns(m.header.stamp)); u=np.frombuffer(bytes(m.data),[('p','f4',3),('i','u4'),('n','u4')]).copy()
            if len(u): u['p']=D.apply(u['p'].astype(float))+s
            m.data=u.tobytes(); x=ser(m)
        elif k=='/odometry/filtered':
            m=de(x,Odometry); p,q=pose(N,ns(m.header.stamp)); u=m.pose.pose; u.position.x,u.position.y,u.position.z=map(float,p); u.orientation.x,u.orientation.y,u.orientation.z,u.orientation.w=map(float,q.as_quat()); x=ser(m)
        elif k=='/tf':
            m=de(x,TFMessage)
            for f in m.transforms:
                if f.header.frame_id=='odom' and f.child_frame_id=='base_link': p,q=pose(N,ns(f.header.stamp)); u=f.transform; u.translation.x,u.translation.y,u.translation.z=map(float,p); u.rotation.x,u.rotation.y,u.rotation.z,u.rotation.w=map(float,q.as_quat())
            x=ser(m)
        W.write(k,x,a)
