import numpy as np, sys
from rosbags.highlevel import AnyReader
from pathlib import Path
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R
seq=sys.argv[1]
ot=[];P=[];Q=[]
with AnyReader([Path(sys.argv[2])]) as r:
    c=[c for c in r.connections if c.topic=='/odometry/filtered']
    for cc,t,raw in r.messages(c):
        m=r.deserialize(raw,cc.msgtype); p=m.pose.pose.position;q=m.pose.pose.orientation
        ot.append(m.header.stamp.sec*1e9+m.header.stamp.nanosec);P.append([p.x,p.y,p.z]);Q.append([q.x,q.y,q.z,q.w])
ot=np.array(ot);P=np.array(P);Q=np.array(Q)
yaw=np.unwrap(R.from_quat(Q).as_euler('zyx')[:,0])
def T(ts):
    i=np.argmin(abs(ot-ts)); M=np.eye(4); M[:3,:3]=R.from_quat(Q[i]).as_matrix(); M[:3,3]=P[i]; return M
scans=[]
with AnyReader([Path(f'bags/forelab_loq/forelab_{seq}')]) as r:
    c=[c for c in r.connections if c.topic=='/velodyne_points']
    for k,(cc,t,raw) in enumerate(r.messages(c)):
        if k%40: continue
        m=r.deserialize(raw,cc.msgtype)
        a=np.frombuffer(m.data,np.uint8).reshape(-1,m.point_step); off={f.name:f.offset for f in m.fields}
        xyz=np.stack([a[:,off[n]:off[n]+4].copy().view('<f4')[:,0] for n in 'xyz'],1)
        rr=np.linalg.norm(xyz,axis=1); xyz=xyz[np.isfinite(xyz).all(1)&(rr>0.8)&(rr<7)&(xyz[:,2]>-0.4)]
        scans.append((m.header.stamp.sec*1e9+m.header.stamp.nanosec,xyz[::3]))
# pairs: 3 s apart (k step 40 -> 4 s), keep pairs with rotation > 30 deg
pairs=[]
for i in range(len(scans)-1):
    t0,t1=scans[i][0],scans[i+1][0]
    i0,i1=np.argmin(abs(ot-t0)),np.argmin(abs(ot-t1))
    if abs(yaw[i1]-yaw[i0])>np.radians(30): pairs.append(i)
print('pairs',len(pairs))
def cost(dx,dy,dth,dt=0):
    V=np.eye(4); V[:3,:3]=R.from_euler('z',dth).as_matrix(); V[:3,3]=[0.03+dx,0.0286+dy,0.652]
    out=[]
    for i in pairs:
        (t0,a),(t1,b)=scans[i],scans[i+1]
        A=(T(t0+dt)@V@np.c_[a,np.ones(len(a))].T).T[:,:3]; B=(T(t1+dt)@V@np.c_[b,np.ones(len(b))].T).T[:,:3]
        out.append(np.median(cKDTree(A).query(B)[0]))
    return np.median(out)
print('base', round(cost(0,0,0),4)); print('dt-0.035', round(cost(0,0,0,-0.035e9),4))
