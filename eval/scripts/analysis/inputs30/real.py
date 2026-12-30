# are the false dynamic boxes real movers? Raw scans: points of the box at t, looked at in the scans 1 and 2 s before and after: seen empty (the ray goes beyond), still occupied, hidden. Control: annotated movers and annotated still agents
import os,sys; J='/home/duccio/Desktop/jo_sim_sins'; os.chdir(J); sys.argv=['x']
import numpy as np,pandas as pd,rosbag2_py as r; from multiprocessing import Pool; from scipy.spatial.transform import Rotation as Ro; from rclpy.serialization import deserialize_message as de; from sensor_msgs.msg import PointCloud2; from sensor_msgs_py import point_cloud2 as pc; import json
S=__import__('os').environ['SINS_SCRATCH']+'/'; B='/home/duccio/datasets_SINS/derived/scan80_root/derived/coda_windows/coda'; P=pd.read_csv(S+'bud/fp2.csv.gz'); P=P[(P.state=='dynamic')&(P.cause=='on nothing annotated')]
AZ,EL=np.radians(.5),np.radians(1.)
def one(w):
    Z=np.load(f'{S}pose/{w}.npz'); G=np.array(json.load(open(f'{B}{w}_gt.json'))['T_base_velodyne']); R=r.SequentialReader(); R.open(r.StorageOptions(uri=B+w,storage_id=''),r.ConverterOptions('','')); R.set_filter(r.StorageFilter(topics=['/velodyne_points'])); C=[]; t=[]
    while R.has_next():
        m=de(R.read_next()[1],PointCloud2); tt=m.header.stamp.sec*10**9+m.header.stamp.nanosec; k=np.argmin(abs(Z['t']-tt)); q=pc.read_points(m,field_names=('x','y','z')); X=np.column_stack([q['x'],q['y'],q['z']]).astype(np.float32); X=X[np.isfinite(X).all(1)]; X=X[np.linalg.norm(X,axis=1)>1]
        T=np.eye(4); T[:3,:3]=Ro.from_quat(Z['I'][k,3:]).as_matrix(); T[:3,3]=Z['I'][k,:3]; T=T@G; n=np.linalg.norm(X,axis=1); I=np.zeros((720,90),np.float32); a=((np.arctan2(X[:,1],X[:,0])+np.pi)/AZ).astype(int)%720; e=np.clip(((np.arcsin(X[:,2]/n)+np.pi/4)/EL).astype(int),0,89); o=np.argsort(-n); I[a[o],e[o]]=n[o]   # nearest return per cell
        C.append((X@T[:3,:3].T.astype(np.float32)+T[:3,3].astype(np.float32),np.linalg.inv(T),I)); t.append(tt/1e9)
    t=np.array(t); out=[]
    zf=lambda k:Z['A'][k,2]
    def ask(tq,x,y,L):
        k=int(np.argmin(abs(t-tq))); X,_,_=C[k]; d=np.hypot(X[:,0]-x,X[:,1]-y)<max(.3,.45*L); zz=X[d,2]; 
        if d.sum()<5: return None
        Q=X[d]; lo=np.percentile(zz,2); Q=Q[Q[:,2]>lo+.25]
        if len(Q)<5: return None
        res=[]
        for dt in(-2.,-1.,1.,2.):
            kk=int(np.argmin(abs(t-tq-dt)))
            if abs(t[kk]-tq-dt)>.2: continue
            Y=Q@C[kk][1][:3,:3].T+C[kk][1][:3,3]; n=np.linalg.norm(Y,axis=1); a=((np.arctan2(Y[:,1],Y[:,0])+np.pi)/AZ).astype(int)%720; e=np.clip(((np.arcsin(Y[:,2]/n)+np.pi/4)/EL).astype(int),0,89); I=C[kk][2]; g=np.where(I[a,e]>0,I[a,e],np.nan); free=(g>n+.5); occ=abs(g-n)<=.5; hid=g<n-.5; c=free.sum()+occ.sum(); res.append((np.sign(dt),free.sum()/c if c>=4 and c>=.3*len(Q) else np.nan))
        b=[f for s,f in res if s<0 and f==f]; a=[f for s,f in res if s>0 and f==f]; return (max(b) if b else np.nan,max(a) if a else np.nan)
    for q in P[P.w==w].itertuples(): u=ask(q.t,q.x,q.y,max(q.l,q.wd)); out.append((w,'false dynamic',q.id,q.t,max(q.l,q.wd),q.h,*(u or (np.nan,np.nan))))
    g=pd.read_csv(B+w+'_gt.csv',keep_default_na=False); g=g[g['class']!=''].astype(dict(x=float,y=float,l=float,w=float,npts=float)); rng=np.random.default_rng(0)
    for i,h in g.groupby('track_id'):
        h=h.sort_values('t_ns'); T=h.t_ns.to_numpy(float)/1e9; xy=h[['x','y']].to_numpy()
        for j in range(0,len(h),7):
            a,b=np.searchsorted(T,T[j]-1),min(np.searchsorted(T,T[j]+1),len(T)-1); d=np.hypot(*(xy[b]-xy[a]))
            if h.npts.iloc[j]<20 or T[b]-T[a]<1.5: continue
            k='annotated mover' if d/(T[b]-T[a])>.5 else 'annotated still' if d<.2 else None
            if k: u=ask(T[j],xy[j,0],xy[j,1],max(h.l.iloc[j],h.w.iloc[j])); out.append((w,k,i,T[j],0,0,*(u or (np.nan,np.nan))))
    return out
if __name__=='__main__':
    with Pool(6) as p: X=pd.DataFrame(sum(p.map(one,sorted(P.w.unique()),chunksize=1),[]),columns='w kind id t L h before after'.split())
    X.to_csv(S+'bud/real.csv.gz',index=False); X['set']=np.where(X.w.str.match('^(0_|10_|16_)'),'dev','unseen')
    def v(q): b,a=q.before,q.after; return pd.Series(dict(n=len(q),told=(b.notna()&a.notna()).sum(),empty_both=((b>.6)&(a>.6)).sum(),occupied_both=((b<.4)&(a<.4)).sum(),mixed=((b.notna()&a.notna())&~((b>.6)&(a>.6))&~((b<.4)&(a<.4))).sum()))
    print(X.groupby(['set','kind']).apply(v,include_groups=False).to_string()); F=X[(X.kind=='false dynamic')]; print(F.groupby('w').apply(v,include_groups=False).to_string()); q=F[(F.before>.6)&(F.after>.6)]; print(q.groupby(['w','id']).agg(n=('t','size'),L=('L','median'),h=('h','median'),t=('t','median')).sort_values('n',ascending=False).head(25).to_string())
