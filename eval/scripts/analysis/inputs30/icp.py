# motion of the LiDAR from consecutive scans alone (point-to-plane ICP, 6 dof) against the poses of the window. usage: icp.py <coda_windows dir> <out dir> windows...
import sys,os,numpy as np,rosbag2_py as r; os.environ['OMP_NUM_THREADS']='1'
from multiprocessing import Pool; from scipy.spatial import cKDTree; from scipy.spatial.transform import Rotation as Ro; from rclpy.serialization import deserialize_message as de; from sensor_msgs.msg import PointCloud2; from nav_msgs.msg import Odometry; from tf2_msgs.msg import TFMessage; from sensor_msgs_py import point_cloud2 as pc
D,O=sys.argv[1:3]; st=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
def read(p,tp,T):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=p,storage_id=''),r.ConverterOptions('','')); R.set_filter(r.StorageFilter(topics=[tp]))
    while R.has_next(): yield de(R.read_next()[1],T)
def vox(X,s): _,i=np.unique(np.floor(X/s).astype(np.int64)@np.array([1,100003,10000600009]),return_index=True); return X[i]
def one(w):
    b=f'{D}/coda{w}'; TL=np.eye(4)
    for m in read(b,'/tf_static',TFMessage):
        for q in m.transforms:
            if q.child_frame_id=='velodyne': v=q.transform; TL[:3,:3]=Ro.from_quat([v.rotation.x,v.rotation.y,v.rotation.z,v.rotation.w]).as_matrix(); TL[:3,3]=v.translation.x,v.translation.y,v.translation.z
    P=[]
    for m in read(b+'_odom','/odometry/filtered',Odometry): p=m.pose.pose; M=np.eye(4); M[:3,:3]=Ro.from_quat([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]).as_matrix(); M[:3,3]=p.position.x,p.position.y,p.position.z; P.append((st(m),M@TL))
    pt=np.array([p[0] for p in P]); PM=np.array([p[1] for p in P]); prev=None; out=[]; rng=np.random.default_rng(0)
    for m in read(b,'/velodyne_points',PointCloud2):
        t=st(m); q=pc.read_points(m,field_names=('x','y','z')); X=np.column_stack([q['x'],q['y'],q['z']]).astype(float); X=X[np.isfinite(X).all(1)]; n=np.linalg.norm(X,axis=1); X=vox(X[(n>2.)&(n<40)],.2)
        T=np.eye(4)
        if prev is not None:
            t0,Y,tree,N,G=prev; T=G.copy(); x=X[rng.choice(len(X),min(4000,len(X)),replace=False)]
            for it,gate in enumerate([.8,.6,.4,.3,.2,.2,.15,.15]):
                z=x@T[:3,:3].T+T[:3,3]; d,j=tree.query(z,distance_upper_bound=gate); k=np.isfinite(d); k[k]&=np.isfinite(N[j[k],0]); z=z[k]; a=N[j[k]]; e=((z-Y[j[k]])*a).sum(1); wt=1/(1+(e/.05)**2); J=np.c_[np.cross(z,a),a]; H=(J*wt[:,None]).T@J; s=np.linalg.solve(H+1e-6*np.eye(6),-(J*wt[:,None]).T@e); R=np.eye(4); R[:3,:3]=Ro.from_rotvec(s[:3]).as_matrix(); R[:3,3]=s[3:]; T=R@T
            out.append((t0,t,*Ro.from_matrix(T[:3,:3]).as_rotvec(),*T[:3,3],k.mean(),np.median(np.abs(e)),len(X)))
        tree=cKDTree(X); _,j=tree.query(X,k=10); Q=X[j]-X[j].mean(1,keepdims=True); ev,U=np.linalg.eigh(np.einsum('nki,nkj->nij',Q,Q)); N=U[:,:,0].copy(); N[ev[:,0]>.05*ev[:,1]]=np.nan; prev=(t,X,tree,N,T)
    np.savez(f'{O}/icp_{w}.npz',icp=np.array(out),pt=pt,pm=PM); return w,len(out)
if __name__=='__main__':
    with Pool(18) as p: print(p.map(one,sys.argv[3:],chunksize=1))
