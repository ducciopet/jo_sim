# usage (evaluation container; paths of 23/12 in the scratch folder, see lib.py there): LiDAR points (odom frame) around every vehicle-class box of any rep, per window
import sys; sys.path[:0]=['/tmp/claude-1000/s/993982150894/scratchpad/box']
from lib import *; from multiprocessing import Pool; from pathlib import Path
from rosbags.highlevel import AnyReader; from harness.ros_io import typestore,stamp_ns
D=Path('/home/duccio/datasets_SINS/derived')
def M(t,q):
    x,y,z,s=q.x,q.y,q.z,q.w; T=np.eye(4); T[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*s),2*(x*z+y*s)],[2*(x*y+z*s),1-2*(x*x+z*z),2*(y*z-x*s)],[2*(x*z-y*s),2*(y*z+x*s),1-2*(x*x+y*y)]]; T[:3,3]=[t.x,t.y,t.z]; return T
def msgs(b,topic):
    with AnyReader([Path(b)],default_typestore=typestore()) as r:
        for k,_,raw in r.messages([k for k in r.connections if k.topic==topic]): yield r.deserialize(raw,k.msgtype)
def one(w):
    ks=[k for (a,k) in DEV+NEW if a==w]; P=pd.concat([pred(w,k) for k in ks]); tv=P[P['class'].isin(VEH)]
    if not len(tv): return w,0
    by=dict(tuple(tv.groupby('t_ns'))); c=w if '_' in w else '0_'+w; b=D/f'coda_windows/coda{c}'; G={}
    for src in (b,D/f'sins_final/dev/{ds(w)}/coda/PS2/{w}_r1/PS2_v2_coda{c}'):
        for m in msgs(src,'/tf_static'):
            for t in m.transforms: T=M(t.transform.translation,t.transform.rotation); G.setdefault(t.header.frame_id,{})[t.child_frame_id]=T; G.setdefault(t.child_frame_id,{})[t.header.frame_id]=np.linalg.inv(T)
    od=[(stamp_ns(m.header),m.child_frame_id,M(m.pose.pose.position,m.pose.pose.orientation)) for m in msgs(D/f'coda_windows/coda{c}_odom','/odometry/filtered')]; ot=np.array([o[0] for o in od]); base=od[0][1]
    q=[(base,np.eye(4))]; seen={base}; X=None; out={}
    for n,T in q:
        if n=='velodyne': X=T; break
        for m,U in G.get(n,{}).items():
            if m not in seen: seen.add(m); q.append((m,T@U))
    for m in msgs(b,'/velodyne_points'):
        t=stamp_ns(m.header); B=by.get(t)
        if B is None: continue
        f={x.name:x.offset for x in m.fields}; a=np.frombuffer(m.data,np.uint8).reshape(-1,m.point_step); p=np.stack([a[:,f[n]:f[n]+4].copy().view(np.float32)[:,0] for n in 'xyz'],1).astype(float); p=p[np.isfinite(p).all(1)]
        T=od[np.argmin(abs(ot-t))][2]@X; p=p@T[:3,:3].T+T[:3,3]; C0=np.unique(B[['x','y']].round(0).to_numpy(),axis=0); k=np.zeros(len(p),bool)
        for z in C0: k|=np.hypot(p[:,0]-z[0],p[:,1]-z[1])<5
        out[str(t)]=p[k].astype(np.float32)
    np.savez(f'{S}pts/{w}.npz',**out); return w,len(out),len(by)
if __name__=='__main__':
    with Pool(9) as p: print(p.map(one,[a for a in dict.fromkeys(w for w,_ in DEV+NEW)],chunksize=1))
