import sys; sys.path[:0]=['eval']
import json,pickle,numpy as np,pandas as pd,itertools
from pathlib import Path
from multiprocessing import Pool
from scipy.spatial import cKDTree
from sklearn.cluster import DBSCAN
from harness.ros_io import typestore,stamp_ns
from rosbags.highlevel import AnyReader
R='/home/duccio/datasets_SINS/derived/coda_windows/'; ST=pickle.load(open('/scr/static.pkl','rb')); TS=typestore()
Q=pd.read_csv('eval/results/dev/fn_kinds_22dec/no_track_movers.csv.gz'); Q=Q[(Q.k==1)&(Q.cls=='Pedestrian')&(Q.kind=='nothing')]
def M(t,q):
    x,y,z,w=q.x,q.y,q.z,q.w; T=np.eye(4); T[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]; T[:3,3]=[t.x,t.y,t.z]; return T
def one(j):
    w,q=j; c=w if '_' in w else '0_'+w; B=None
    for t in TS.deserialize_cdr(ST[R+'coda'+c][0],'tf2_msgs/msg/TFMessage').transforms:
        if t.child_frame_id=='velodyne': B=M(t.transform.translation,t.transform.rotation)
    od={}
    with AnyReader([Path(R+f'coda{c}_odom')],default_typestore=TS) as r:
        for x,_,b in r.messages([x for x in r.connections if 'Odometry' in x.msgtype]): m=r.deserialize(b,x.msgtype); od[stamp_ns(m.header)]=M(m.pose.pose.position,m.pose.pose.orientation)
    ot=np.array(sorted(od)); g=pd.read_csv(R+f'coda{c}_gt.csv',keep_default_na=False); t0=g.t_ns.min()/1e9; g=g[g['class']!='']; out=[]; q=q.assign(tt=t0+q.t); need=q.tt.to_numpy()
    with AnyReader([Path(R+'coda'+c)],default_typestore=TS) as r:
        for x,_,b in r.messages([x for x in r.connections if x.topic=='/velodyne_points']):
            m=r.deserialize(b,x.msgtype); s=stamp_ns(m.header); t=s/1e9; h=q[(need>=t-.03)&(need<t+.07)]
            if h.empty: continue
            f={a.name:a.offset for a in m.fields}; d=np.frombuffer(bytes(m.data),np.uint8).reshape(-1,m.point_step); P=np.stack([d[:,f[a]:f[a]+4].copy().view('<f4')[:,0] for a in 'xyz'],1).astype(float); P=P[np.isfinite(P).all(1)&(np.abs(P).max(1)>.5)&(np.abs(P[:,0])<25)&(np.abs(P[:,1])<25)]
            T=od[ot[np.argmin(abs(ot-s))]]@B; P=P@T[:3,:3].T+T[:3,3]
            for a in h.itertuples():
                u=g[g.track_id==a.id].astype({k:float for k in 'x y z l w h yaw'.split()}); u=u.iloc[(u.t_ns-s).abs().argmin()]; dx,dy=P[:,0]-u.x,P[:,1]-u.y; C,Z=np.cos(u.yaw),np.sin(u.yaw)
                near=np.hypot(dx,dy)<2; inb=(abs(C*dx+Z*dy)<u.l/2+.1)&(abs(-Z*dx+C*dy)<u.w/2+.1)&(abs(P[:,2]-u.z)<u.h/2+.1); floor=u.z-u.h/2; N=P[near]; I=inb[near]; k=N[:,2]>floor+.15
                raw=int(I.sum()); N,I=N[k],I[k]; ng=int(I.sum())
                v=np.unique(np.floor(N/.1).astype(int),axis=0,return_index=True)[1] if len(N) else []; V,Iv=N[v],I[v]; nv=int(Iv.sum()) if len(V) else 0
                rg=np.hypot(*(np.array([u.x,u.y])-T[:2,3])); eps=.18+(.45-.18)*min(rg/15,1); ez=max(eps,1.4*rg*np.tan(np.radians(.33))); lab=np.full(len(V),-1)
                if len(V)>=8: lab=DBSCAN(eps=eps,min_samples=8).fit(V*[1,1,eps/ez]).labels_
                L=lab[Iv] if len(V) else np.array([]); cl=[z for z in np.unique(L) if z>=0]; vol=ext=0; own=0
                if cl: z=max(cl,key=lambda z:(L==z).sum()); K=V[lab==z]; e=np.ptp(K,axis=0); vol=e.prod(); ext=max(e[:2]); own=(L==z).sum()/len(K)
                why='few raw (<8)' if raw<8 else 'ground crop' if ng<8 else 'voxel (<8 left)' if nv<8 else 'too sparse' if not cl else 'small box' if vol<.02 else 'cluster ok'
                out.append((w,a.id,a.t,raw,ng,nv,round(rg,1),why,round(vol,3),round(ext,2),round(own,2),round(N[I][:,2].max()-floor,2) if ng else 0,int(near.sum())))
    return out
with Pool(9) as p: D=pd.DataFrame([r for x in p.imap_unordered(one,list(Q.groupby('w'))) for r in x],columns='w id t raw noground voxel range why vol ext own top near2m'.split())
pd.set_option('display.width',200); D=D.drop_duplicates(['w','id','t']); print('rows wanted',len(Q),'found',len(D)); print(D.groupby(['w','why']).size().unstack(fill_value=0)); print(D.groupby('why')[['raw','noground','voxel','range','vol','ext','own','top']].median()); print(D.groupby(['w','id']).agg(n=('t','size'),raw=('raw','median'),vox=('voxel','median'),range=('range','median'),why=('why',lambda q:q.value_counts().to_dict())).sort_values('n',ascending=False).head(10).to_string()); D.to_csv('/scr/raw.csv',index=False)
