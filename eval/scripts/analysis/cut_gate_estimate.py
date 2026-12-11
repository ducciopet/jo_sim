# offline estimate of yolo_refine_cut_gated on V7d SLXR rep-1 logs: tall and multi-leaf triggers exactly from the log;
# side trigger approximated by the share of the pre-cut footprint area outside the leaf footprint (+0.1 m margin)
import re, numpy as np, pandas as pd
from pathlib import Path
R=Path('/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/scanleaf4_dell/coda/SLXR')
RX=re.compile(r'\[(\d+\.\d+)\] \[dbscan_detector_node\]: yolo_refine: ACCEPTED \((\w+) leaf (\d+) class=(\w+), leaf_pos=\[([^\]]+)\] leaf_size=\[([^\]]+)\]\) -> fused obj BEFORE cut: pos=\[([^\]]+)\] size=\[([^\]]+)\]')
f=lambda s:np.array([float(x) for x in s.split(',')])
aud=pd.read_csv('eval/results/dev/scanleaf/cut_audit.csv'); aud=aud[aud.rep==1]
out=[]
for w in ['w1','10_w1','10_w2','10_w3','10_w4','10_w5','16_w1']:
    c=f'coda{w}' if '_' in w else f'coda0_{w}'
    t=(R/f'{w}_r1'/f'SLXR_v2_{c}_logs'/'det.log').read_text()
    M=[m.groups() for m in RX.finditer(t)]
    # leaves of one scan = same camera, wall times within 5 ms of the first in a burst
    rows=[]
    for a,cam,li,cls,lp,ls,pp,ps in M: rows.append((float(a),cam,cls,f(lp),f(ls),f(pp),f(ps)))
    for i,(a,cam,cls,lp,ls,pp,ps) in enumerate(rows):
        tall=ps[2]>ls[2]+1.0
        multi=any(abs(b-a)<0.005 and cb==cam and j!=i and abs(lq[0]-pp[0])<=ps[0]/2 and abs(lq[1]-pp[1])<=ps[1]/2 for j,(b,cb,_,lq,_,_,_) in enumerate(rows[max(0,i-12):i+12],start=max(0,i-12)))
        ix=max(0,min(pp[0]+ps[0]/2,lp[0]+ls[0]/2+0.1)-max(pp[0]-ps[0]/2,lp[0]-ls[0]/2-0.1)); iy=max(0,min(pp[1]+ps[1]/2,lp[1]+ls[1]/2+0.1)-max(pp[1]-ps[1]/2,lp[1]-ls[1]/2-0.1))
        side=1-ix*iy/max(ps[0]*ps[1],1e-6)>=0.2
        out.append(dict(w=w,cls=cls,plong=max(ps[0],ps[1]),llong=max(ls[0],ls[1]),tall=tall,multi=multi,side=side,cut=tall or multi or side))
d=pd.DataFrame(out)
print('n',len(d)); print('cut share by class:'); print(d.groupby('cls')[['cut','side','tall','multi']].mean().round(2))
# join with audit classes (same order per window: audit kept rows in log order filtered by GT time range) -> approximate by class only
print('audit kinds rep1:'); print(aud.groupby('cls').kind.value_counts(normalize=True).round(2))
p=d[d.cls=='person']
print('person pre-cut long side, side-triggered vs not:'); print(p.groupby('side').plong.describe(percentiles=[.5,.9]).round(2))
print('side-triggered persons with pre-cut long side <= 1.0 m:', round((p[p.side].plong<=1.0).mean(),2))
mx={'person':1.0,'bicycle':2.0,'motorbike':2.5,'car':5.5,'truck':12.0,'bus':14.0}
d['side2']=d.side&(d.plong>d.cls.map(mx).fillna(0)); d['cut2']=d.side2|d.tall|d.multi
print('cut share with class size condition:'); print(d.groupby('cls').cut2.mean().round(3)); print('all', round(d.cut2.mean(),3))
