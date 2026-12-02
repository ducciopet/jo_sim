import rosbag2_py, struct, numpy as np, bisect
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
import sensor_msgs_py.point_cloud2 as pc2
def _q(x,y,z,w):
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
class R:
    @staticmethod
    def from_quat(q):
        class _M:
            def as_matrix(s): return _q(*q)
        return _M()
def rd(uri, topics):
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=uri,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next(): yield r.read_next()
def T(tr):
    t=tr.translation; q=tr.rotation; M=np.eye(4); M[:3,:3]=R.from_quat([q.x,q.y,q.z,q.w]).as_matrix(); M[:3,3]=[t.x,t.y,t.z]; return M
od=[]
for tp,d,_ in rd('in/coda0_w1_odom',['/odometry/filtered']):
    m=deserialize_message(d,Odometry); p=m.pose.pose
    M=np.eye(4); M[:3,:3]=R.from_quat([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]).as_matrix(); M[:3,3]=[p.position.x,p.position.y,p.position.z]
    od.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,M))
st={}
for tp,d,_ in rd('in/coda0_w1',['/tf_static']):
    for tr in deserialize_message(d,TFMessage).transforms: st[tr.child_frame_id]=(tr.header.frame_id,T(tr.transform))
print({k:v[0] for k,v in st.items()})
ts=[o[0] for o in od]; out=open('scans.bin','wb'); n=0
for tp,d,_ in rd('in/coda0_w1',['/velodyne_points']):
    m=deserialize_message(d,PointCloud2); t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    f=m.header.frame_id; Tbl=np.eye(4)
    while f in st and f!='base_link': p,M=st[f]; Tbl=M@Tbl; f=p
    i=min(range(max(0,bisect.bisect_left(ts,t)-1),min(len(ts),bisect.bisect_left(ts,t)+1)),key=lambda j:abs(ts[j]-t))
    Tg=od[i][1]; P=pc2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True).astype(np.float64)
    P=P[np.linalg.norm(P[:,:2],axis=1)<25]
    G=(Tg@Tbl@np.c_[P,np.ones(len(P))].T).T[:,:3]
    out.write(struct.pack('<d',t)); out.write(Tg.astype('<f8').tobytes(order='C')); out.write(struct.pack('<q',len(G))); out.write(G.astype('<f8').tobytes()); n+=1
print('scans',n,'frame chain ok')
