import pandas as pd,numpy as np
D=pd.read_csv('/scr/tp/rows.csv.gz',keep_default_na=False); D=D[D.arm=='PS2']; pd.set_option('display.width',200)
D['tp']=D.kind=='TP'; print('TP/FP per rep',D.tp.sum()/5,(~D.tp).sum()/5)
V=D[D.cls.isin(['car','truck','bus','bicycle','motorcycle'])]; print(V.groupby(['cls','state','tp']).size().unstack(fill_value=0)/5)
def m(d,L,W,H): return (d.L<L)&(d.W<W)&(d.h>H*d.L)
for L,W,H in [(.7,.3,2.),(.8,.4,2.),(1.,.4,1.7),(1.,.5,1.5),(1.3,.6,1.5)]:
    for st in ('potentially_dynamic',None):
        d=V if st is None else V[V.state==st]; q=d[m(d,L,W,H)]
        print(f'vertical thin L<{L} W<{W} h/L>{H}',st or 'any','TP',q.tp.sum()/5,'FP',(~q.tp).sum()/5,'windows FP',(q[~q.tp].groupby('w').size()/5).to_dict(),'TP',(q[q.tp].groupby('w').size()/5).to_dict())
# are the annotations of the pickups present at the FP times?
R='/home/duccio/datasets_SINS/derived/coda_windows/'
for w,c,x,y in (('10_w1','10_w1',-58.9,143.1),('10_w1','10_w1',-67.1,142.4),('w1','0_w1',-25.1,33.4),('10_w1','10_w1',-57.1,132.7),('10_w1','10_w1',-54.1,135.2)):
    g=pd.read_csv(R+f'coda{c}_gt.csv',keep_default_na=False); t0=g.t_ns.min(); g=g[g['class']!=''].astype({k:float for k in 'x y l w yaw'.split()}); g['t']=(g.t_ns-t0)/1e9
    dx,dy=x-g.x,y-g.y; a=np.maximum(abs(np.cos(g.yaw)*dx+np.sin(g.yaw)*dy)-g.l/2,0); b=np.maximum(abs(-np.sin(g.yaw)*dx+np.cos(g.yaw)*dy)-g.w/2,0); g=g[np.hypot(a,b)<.5]
    f=D[(~D.tp)&(D.w==w)&(np.hypot(D.x-x,D.y-y)<1.5)&(D.kind=='none')]
    print(w,(x,y),'annotated box there:',{k:(len(v),round(v.t.min(),1),round(v.t.max(),1)) for k,v in g.groupby(['track_id','class'])},'| FP t',f.t.min(),f.t.max(),'n/rep',len(f)/5)
