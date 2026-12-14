# centre jitter of matched person tracks: |(track-GT)_t - (track-GT)_{t-1}| per 0.1 s tick, same track id, in vs out of FOV, B0 vs SLG
import sys, argparse; sys.path.insert(0,'eval/scripts/analysis')
import displaced_diag as D, numpy as np, pandas as pd
from concurrent.futures import ProcessPoolExecutor
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry
def one(job):
    arm,w,k=job; c=w if '_' in w else f'0_{w}'; t=arm if k==1 else f'{arm}r{k}'
    run=D.RUN/arm/f'{w}_r{k}'/f'{t}_v2_coda{c}'
    a=argparse.Namespace(**D.BASE); a.gt=str(D.W/f'coda{c}_gt.csv'); a.odom=str(D.W/f'coda{c}_odom'); a.run=str(run); a.coda_root='/mnt/nas-imperatore/datasets_SINS/CODa'
    odom=load_odometry(a.odom); gt,ign,frames,_=D.CE.build_gt(a.gt,odom,a)
    pred,_,_=load_obstacles(a.run,None); pred,_,_=D.CE.filter_pred(pred,ign,frames,odom,D.CE.odom_ground_z(a.odom),a)
    raw=pd.read_csv(a.gt,keep_default_na=False); raw=raw[raw.track_id!=-1]; cls=raw.groupby('track_id')['class'].first().to_dict()
    fov={i:(g.t_ns.to_numpy()/1e9,(g.in_fov.astype(str)=='True').to_numpy()) for i,g in raw.sort_values('t_ns').groupby('track_id')}
    cfg=EvalConfig(match_dist=1.0,label_mode='merged',skip_missing_gt=False)
    grid=make_grid(gt,cfg); G=sample_gt(gt,grid,cfg); P=sample_pred(pred,grid,cfg)
    prev={}; J={'in':[],'out':[]}
    for tg,gts,preds in zip(grid,G,P):
        m,_=_match(gts,preds,1.0); cur={}
        for i,j,_ in m:
            gid=gts[i][0]
            if cls.get(gid)!='Pedestrian': continue
            off=np.array([preds[j][1]-gts[i][1],preds[j][2]-gts[i][2]]); cur[gid]=(tg,preds[j][0],off)
            if gid in prev and prev[gid][1]==preds[j][0] and tg-prev[gid][0]<0.15:
                ft,fv=fov[gid]; f='in' if fv[int(np.argmin(np.abs(ft-tg)))] else 'out'
                J[f].append(float(np.hypot(*(off-prev[gid][2]))))
        prev=cur
    return arm,w,J
W=['16_w1','10_w2','10_w1','10_w4','w1','w2','w3','10_w3','10_w5']
with ProcessPoolExecutor(6) as ex: R=list(ex.map(one,[(a,w,k) for a in ('B0','SLG') for w in W for k in (1,2,3)]))
for scope in (['16_w1'],W):
    for a in ('B0','SLG'):
        for f in ('in','out'):
            x=np.array([v for r in R if r[0]==a and r[1] in scope for v in r[2][f]])
            print('16_w1' if len(scope)==1 else 'all9', a, f, 'n',len(x),'jitter median %.3f p90 %.3f share>0.3m %.1f%%'%(np.median(x),np.percentile(x,90),100*(x>0.3).mean()))
