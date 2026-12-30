# error budget of complete runs, one exclusive cause per missed / false row. e4, coda_v22cr (CB)
import os,sys,json,argparse; J='/home/duccio/Desktop/jo_sim_sins'; os.chdir(J); sys.path[:0]=[J+'/eval']; sys.argv=['x']
import numpy as np,pandas as pd,coda_eval as C,rosbag2_py as rb; from multiprocessing import Pool; from harness.metrics import EvalConfig,make_grid,sample_gt,sample_pred,_match,evaluate; from harness.ros_io import load_obstacles,load_odometry; from harness.tracks import objects
from rclpy.serialization import deserialize_message as de; from vision_msgs.msg import Detection3DArray
D='/home/duccio/datasets_SINS/derived'; OUT=__import__('os').environ['SINS_SCRATCH']+'/bud/ok/'
DEV='0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1'.split(); UN='2_s1 2_s2 2_s3 2_s4 3_s1 3_s2 18_s1 18_s2 18_s3'.split()
def yawq(q): return np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def rd(b,tp):
    R=rb.SequentialReader(); R.open(rb.StorageOptions(uri=b,storage_id='mcap'),rb.ConverterOptions('','')); R.set_filter(rb.StorageFilter(topics=tp)); T={k:{} for k in tp}
    while R.has_next():
        k,x,_=R.read_next(); m=de(x,Detection3DArray); T[k][m.header.stamp.sec*10**9+m.header.stamp.nanosec]=[(d.bbox.center.position.x,d.bbox.center.position.y,d.bbox.size.x,d.bbox.size.y,d.bbox.size.z,yawq(d.bbox.center.orientation),d.id,d.results[0].hypothesis.class_id if d.results else '') for d in m.detections]
    return T
def inside(b,x,y,m=0.):
    dx,dy=x-b[0],y-b[1]; c,s=np.cos(b[5]),np.sin(b[5]); return abs(c*dx+s*dy)<=b[2]/2+m and abs(-s*dx+c*dy)<=b[3]/2+m
def one(w):
    c=argparse.Namespace(**json.load(open(f"eval/results/dev/smallbox36_aw/e4_SB_{w.replace('_s','_w')}.json"))['config']); c.gt=f'{D}/frontcal_root/derived/coda_windows_fov/coda{w}_gt.csv' if w[:2] in ('0_','10') else c.gt
    run=f'{D}/sins_final/dev/coastmotion36_aw/coda/CB/{w}_r1/CB_v2_coda{w}'; od=load_odometry(c.odom); gt,ign,fr,_=C.build_gt(c.gt,od,c); z=C.odom_ground_z(c.odom); o=load_obstacles(run,topic=None)[0]; p,gate,_=C.joint_ignore(o,ign,fr,od,z,c)
    cfg=EvalConfig(match_dist=c.match_dist,label_mode='full',skip_missing_gt=False,frame_times=None,pred_gate_fn=gate); s=evaluate(gt,p,cfg).to_dict(); p2,gate,_=C.joint_ignore(o,ign,fr,od,z,c); cfg.pred_gate_fn=gate
    T=rd(run,['/sins/tracker/tracks','/sins/dbscan_detector/fused/detections3d']); TT,DT=T['/sins/tracker/tracks'],T['/sins/dbscan_detector/fused/detections3d']; tk={k:np.array(sorted(v)) for k,v in (('t',TT),('d',DT))}
    at=lambda V,K,t:V[K[np.argmin(abs(K-t*1e9))]]
    raw=pd.read_csv(c.gt,keep_default_na=False); raw=raw[raw['class']!='']; A={i:(g.t_ns.to_numpy(float)/1e9,g.npts.astype(float).to_numpy(),(g.in_fov.astype(str)=='True').to_numpy(),g['class'].iloc[0],g[['l','w','h']].astype(float).to_numpy()) for i,g in raw.groupby('track_id')}
    ob=objects(p2); pb={(int(t),int(i)):r for t,i,*r in zip(ob.t_ns,ob.track_id,ob.x,ob.y,ob.l,ob.w,ob.h,ob.yaw)}; pt=np.unique(p2.t_ns.to_numpy()); O=np.array([od.t_ns/1e9,od.x,od.y]).T if hasattr(od,'t_ns') else None
    grid=np.unique(gt.t_ns.to_numpy())/1e9+5e-7; FN,FP=[],[]
    for tg,G,P0 in zip(grid,sample_gt(gt,grid,cfg),sample_pred(p2,grid,cfg)):
        P=gate(tg,G,P0); M=_match(G,P,c.match_dist)[0]; mg={i:j for i,j,_ in M}; mp={j:i for i,j,_ in M}; j0=np.searchsorted(pt/1e9,tg+1e-6)-1; st=int(pt[j0]) if j0>=0 else -1; tr=at(TT,tk['t'],tg); dt=at(DT,tk['d'],tg)
        box=[pb.get((st,int(q[0]))) for q in P]; bb=[(b[0],b[1],b[2],b[3],b[4],b[5]) if b else (q[1],q[2],.5,.5,1,0) for b,q in zip(box,P)]
        for i,g in enumerate(G):
            if i in mg: continue
            gid,x,y,s_=g[:4]; a=A[gid]; q=int(np.argmin(abs(a[0]-tg))); L=max(a[4][q][:2])
            dp=[np.hypot(r[1]-x,r[2]-y) for r in P]; free=[j for j in range(len(P)) if j not in mp]
            off=[dp[j] for j in free if dp[j]<=max(2.5,L)]; sw=[j for j in mp if inside(bb[j],x,y,.1) or dp[j]<=1.]
            ntr=[(np.hypot(b[0]-x,b[1]-y),b) for b in tr if np.hypot(b[0]-x,b[1]-y)<=1. or inside(b,x,y)]; nd=[(np.hypot(b[0]-x,b[1]-y),b) for b in dt if np.hypot(b[0]-x,b[1]-y)<=1. or inside(b,x,y)]
            t=min(ntr,key=lambda e:e[0]) if ntr else None; e=min(nd,key=lambda e:e[0]) if nd else None
            FN.append(dict(w=w,t=tg,gid=gid,cls=a[3],x=x,y=y,state=s_,fov=bool(a[2][q]),npts=a[1][q],L=L,off=min(off) if off else np.nan,swal=len(sw)>0,trd=t[0] if t else np.nan,trs=t[1][7] if t else '',trid=t[1][6] if t else '',trl=max(t[1][2:4]) if t else np.nan,ded=e[0] if e else np.nan,decls=e[1][7] if e else '',del_=max(e[1][2:4]) if e else np.nan))
        for j,r in enumerate(P):
            if j in mp: continue
            x,y=r[1],r[2]; dg=[(np.hypot(g[1]-x,g[2]-y),i) for i,g in enumerate(G)]; n=min(dg) if dg else (np.inf,-1); cont=[i for i,g in enumerate(G) if inside(bb[j],g[1],g[2])]
            b=box[j]; FP.append(dict(w=w,t=tg,id=int(r[0]),state=r[3],x=x,y=y,l=b[2] if b else np.nan,wd=b[3] if b else np.nan,h=b[4] if b else np.nan,near=n[0],near_matched=n[1] in mg,near_gid=G[n[1]][0] if dg else '',near_L=max(A[G[n[1]][0]][4][0][:2]) if dg else np.nan,cont=len(cont)))
    return w,[s['fp'],s['fn'],s['idsw'],s['num_gt']],FN,FP
if __name__=='__main__':
    with Pool(9) as q: R=q.map(one,DEV+UN,chunksize=1)
    pd.DataFrame(sum((r[2] for r in R),[])).to_csv(OUT+'fn.csv.gz',index=False); pd.DataFrame(sum((r[3] for r in R),[])).to_csv(OUT+'fp.csv.gz',index=False)
    for n,W in (('dev',DEV),('unseen',UN)): q=[r for r in R if r[0] in W]; print(n,'score fp fn idsw gt',np.sum([r[1] for r in q],0),'rows here fn',sum(len(r[2]) for r in q),'fp',sum(len(r[3]) for r in q))
    json.dump({r[0]:[int(v) for v in r[1]] for r in R},open(OUT+'tot.json','w'))
