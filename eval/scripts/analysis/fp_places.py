# False boxes (no annotated agent within 1 m) by place and state, both arms of classrec36 on four windows; evaluation container, from the repository root: fp_places.py
import sys,json,argparse; sys.path[:0]=['eval','eval/scripts/analysis']; import numpy as np,pandas as pd; from multiprocessing import Pool
import coda_eval as C; from harness.ros_io import load_obstacles
R='/home/duccio/datasets_SINS/derived/sins_final/dev/classrec36_aw/coda'
def one(k):
    w,a=k; it=w.replace('_w','_s'); p=load_obstacles(f'{R}/{a}/{it}_r1/{a}_v2_coda{it}')[0]; p=p[p.l.notna()].copy(); g=pd.read_csv(f'/home/duccio/datasets_SINS/derived/scan80_root/derived/coda_windows/coda{it}_gt.csv',keep_default_na=False); fr=np.unique(g.t_ns.astype('int64')); g=g[g['class']!='']
    G={int(t):q[['x','y']].astype(float).to_numpy() for t,q in g.groupby('t_ns')}; o=[]
    for t,q in p.groupby('t_ns'):
        f=int(fr[np.argmin(abs(fr-t))]); 
        if abs(f-t)>1e8: continue
        B=G.get(f,np.zeros((0,2)))
        for r in q.itertuples():
            if not len(B) or np.hypot(*(B-[r.x,r.y]).T).min()>1: o.append((w,a,r.state,round(r.x/3),round(r.y/3)))
    return pd.DataFrame(o,columns=['w','arm','state','x','y'])
with Pool(8) as P: A=pd.concat(P.map(one,[(w,a) for w in ('0_w2','10_w1','16_w1','2_w2') for a in ('BA','CR')]))
print(A.groupby(['w','state','arm']).size().unstack().to_string()); T=A.groupby(['w','state','x','y','arm']).size().unstack(fill_value=0); print(T[(T.BA-T.CR).abs()>14].to_string())
