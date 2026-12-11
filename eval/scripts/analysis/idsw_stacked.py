#!/usr/bin/env python3
"""V7c diagnosis (11/12): per GT object and frame, two fused detections within 0.8 m ("pair") and of those the ones
stacked (centres < 0.4 m apart; classed + unclassed counted apart). -> eval/results/dev/scanleaf/idsw_diag_stacked.csv"""
import sys, numpy as np, pandas as pd
sys.path[:0]=['eval','eval/scripts/analysis']
import idsw_diag as D, coda_eval as CE
from harness.metrics import EvalConfig, make_grid, sample_gt
from rosbags.highlevel import AnyReader
from person_misses import typestore
from concurrent.futures import ProcessPoolExecutor
def one(job):
    a,w,k=job; run=D.N/a/f'{w}_r{k}'/f'{D.tag(a,k)}_v2_{D.win(w)}'; A=D.args_e3(w,run)
    odom=CE.load_odometry(A.odom); gt,ign,frames,_=CE.build_gt(A.gt,odom,A)
    cfg=EvalConfig(match_dist=1.0,label_mode='merged',skip_missing_gt=False); grid=make_grid(gt,cfg); G=sample_gt(gt,grid,cfg)
    with AnyReader([run],default_typestore=typestore()) as r:
        M=[]
        for c,_,raw in r.messages([c for c in r.connections if c.topic=='/sins/dbscan_detector/fused/detections3d']):
            m=r.deserialize(raw,c.msgtype)
            M.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,[(d.bbox.center.position.x,d.bbox.center.position.y,d.bbox.center.position.z,d.bbox.size.z,
                     any(h.hypothesis.class_id not in ('L','') for h in d.results)) for d in m.detections]))
    M.sort(key=lambda z:z[0]); T=np.array([z[0] for z in M])
    o=dict(arm=a,w=w,k=k,gt=0,pair=0,stack=0,stack_cls_uncls=0)
    for tg,gts in zip(grid,G):
        i=np.searchsorted(T,tg+1e-6)-1
        if i<0: continue
        de=M[i][1]
        for _,x,y,_ in gts:
            o['gt']+=1
            nb=sorted([b for b in de if np.hypot(b[0]-x,b[1]-y)<=0.8],key=lambda b:np.hypot(b[0]-x,b[1]-y))
            if len(nb)<2: continue
            o['pair']+=1; p,q=nb[:2]
            if np.hypot(p[0]-q[0],p[1]-q[1])<0.4:
                o['stack']+=1; o['stack_cls_uncls']+=p[4]!=q[4]
    return o
if __name__=='__main__':
    with ProcessPoolExecutor(6) as ex:
        r=pd.DataFrame(list(ex.map(one,[(a,w,k) for w in D.WS for a in D.ARMS for k in (1,2,3)])))
    r.to_csv('eval/results/dev/scanleaf/idsw_diag_stacked.csv',index=False)
    g=r.groupby('arm')[['gt','pair','stack','stack_cls_uncls']].sum()/3; print(g.round(0).to_string())
    print((r.groupby(['w','arm'])['stack'].sum()/3).unstack().round(0).to_string())
