# what a fragment does to the person's track: replay arms none (no small boxes) and all (with them)
import sys,os,json,argparse; J=str(__import__('pathlib').Path(__file__).resolve().parents[4]); os.chdir(J); sys.path[:0]=[J+'/eval']; WS=sys.argv[1:]; sys.argv=['x']; F=__import__('os').environ['FRAG']
import numpy as np,pandas as pd,rosbag2_py as r; from multiprocessing import Pool; from rclpy.serialization import deserialize_message as de; from vision_msgs.msg import Detection3DArray
def rd(b,tp):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=b,storage_id='mcap'),r.ConverterOptions('','')); R.set_filter(r.StorageFilter(topics=tp)); T={k:{} for k in tp}
    while R.has_next():
        k,x,_=R.read_next(); m=de(x,Detection3DArray); T[k][m.header.stamp.sec*10**9+m.header.stamp.nanosec]=[(d.bbox.center.position.x,d.bbox.center.position.y,d.bbox.size.x,d.bbox.size.y,d.bbox.size.z,d.id,d.results[0].hypothesis.class_id if d.results else '') for d in m.detections]
    return T
def one(w):
    it=w.replace('_w','_s'); D=__import__('os').environ['SINS_DERIVED']; dt=rd(f'{D}/sins_final/dev/smallbox36_aw/coda/SC/{it}_r1/SC_v2_coda{it}',['/sins/dbscan_detector/fused/detections3d'])['/sins/dbscan_detector/fused/detections3d']; T=rd(f'{F}/{it}/bag',['/none/tracks','/all/tracks']); N,A=T['/none/tracks'],T['/all/tracks']
    g=pd.read_csv(f'{D}/scan80_root/derived/coda_windows/coda{it}_gt.csv',keep_default_na=False); g=g[g['class']=='Pedestrian']; G={i:q[['t_ns','x','y']].astype(float).to_numpy() for i,q in g.groupby('track_id')}; ts=sorted(set(dt)&set(N)&set(A)); O=[]
    def near(L,x,y,q): d=[(np.hypot(o[0]-x,o[1]-y),o) for o in L]; d=[e for e in d if e[0]<q]; return min(d,key=lambda e:e[0]) if d else None
    for i,P in G.items():
        for k,t in enumerate(ts):
            j=np.searchsorted(P[:,0],t)
            if j<1 or j>=len(P) or P[j,0]-P[j-1,0]>3e8: continue
            f=(t-P[j-1,0])/(P[j,0]-P[j-1,0]); x,y=P[j-1,1:]*(1-f)+P[j,1:]*f; B=[o for o in dt[t] if np.hypot(o[0]-x,o[1]-y)<.8]; sm=[o for o in B if o[2]*o[3]*o[4]<.02]; bg=[o for o in B if o[2]*o[3]*o[4]>=.02]
            n,a=near(N[t],x,y,1.),near(A[t],x,y,1.)
            O.append(dict(w=w,id=i,k=k,sm=len(sm),big=len(bg),dsm=min((np.hypot(o[0]-x,o[1]-y) for o in sm),default=np.nan),dbig=min((np.hypot(o[0]-x,o[1]-y) for o in bg),default=np.nan),hsm=max((o[4] for o in sm),default=np.nan),fsm=max((max(o[2],o[3]) for o in sm),default=np.nan),en=n[0] if n else np.nan,ea=a[0] if a else np.nan,sn=n[1][6] if n else '-',sa=a[1][6] if a else '-',idn=n[1][5] if n else '',ida=a[1][5] if a else '',nn=sum(np.hypot(o[0]-x,o[1]-y)<1 for o in N[t]),na=sum(np.hypot(o[0]-x,o[1]-y)<1 for o in A[t])))
    return O
if __name__=='__main__':
    with Pool(9) as p: X=pd.DataFrame(sum(p.map(one,WS,chunksize=1),[]))
    X.to_csv(F+'/mech.csv.gz',index=False); X['case']=np.where(X.sm==0,'no fragment',np.where(X.big>0,'fragment + normal box','fragment alone'))
    ok=lambda s:(s!='-').mean()
    print(X.groupby('case').apply(lambda q:pd.Series(dict(n=len(q),frag_err=q.dsm.median(),box_err=q.dbig.median(),frag_h=q.hsm.median(),frag_side=q.fsm.median(),track_none=ok(q.sn),track_all=ok(q.sa),err_none=q.en.median(),err_all=q.ea.median(),p90_none=q.en.quantile(.9),p90_all=q.ea.quantile(.9),dyn_none=(q.sn=='dynamic').mean(),dyn_all=(q.sa=='dynamic').mean(),tracks_none=q.nn.mean(),tracks_all=q.na.mean())),include_groups=False).round(3).T.to_string())
    # after the first fragment of a person: scans +1..+20
    X=X.sort_values(['w','id','k']); R=[]
    for (w,i),q in X.groupby(['w','id']):
        q=q.set_index('k'); s=[k for k in q.index[q.sm>0] if not (q.sm.reindex(range(k-10,k)).fillna(0)>0).any()]
        for k in s:
            c=q.at[k,'case'] if 'case' in q else ''; bef=q.reindex(range(k-3,k)); 
            if not ((bef.sn=='dynamic').any() and (bef.sa=='dynamic').any()): continue
            for h in range(0,31):
                if k+h in q.index: z=q.loc[k+h]; R.append((c,h,z.sn=='dynamic',z.sa=='dynamic',z.idn==q.at[k-1,'idn'] if k-1 in q.index else np.nan,z.ida==q.at[k-1,'ida'] if k-1 in q.index else np.nan,z.en,z.ea))
    R=pd.DataFrame(R,columns='case h dyn_none dyn_all same_id_none same_id_all err_none err_all'.split()); print(R[R.h.isin([0,1,2,3,5,8,12,20,30])].groupby(['case','h']).agg(n=('dyn_none','size'),dyn_none=('dyn_none','mean'),dyn_all=('dyn_all','mean'),id_none=('same_id_none',lambda s:s.astype(float).mean()),id_all=('same_id_all',lambda s:s.astype(float).mean()),err_none=('err_none','median'),err_all=('err_all','median')).round(3).to_string())
