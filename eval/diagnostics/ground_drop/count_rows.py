import pandas as pd,numpy as np
D=pd.read_csv('/scr/raw.csv',dtype={'w':str}); print(D.groupby(['why',D.w=='16_w1']).size().unstack(fill_value=0).rename(columns={False:'others',True:'16_w1'}).to_string()); 
T0={}
import glob
for w in D.w.unique():
    c=w if '_' in w else '0_'+w; T0[w]=pd.read_csv(f'/home/duccio/datasets_SINS/derived/coda_windows/coda{c}_gt.csv',usecols=['t_ns']).t_ns.min()/1e9
for tag in ('d0','d3','d5'):
    G={w:pd.read_csv(f'/scr/gg/{w}.{tag}.csv',names='t id e fov'.split()) for w in D.w.unique()}
    def e(r):
        g=G[r.w]; g=g[g.id==r.id]; d=(g.t-T0[r.w]-r.t).abs()
        return g.e[d.idxmin()] if len(g) and d.min()<.07 else np.nan
    D[tag]=[e(r) for r in D.itertuples()]
D['b0']=pd.cut(D.d0,[-9,.4,9],labels=['ground ok','ground >0.4 too high']); print(D.groupby(['why','b0'],observed=True,dropna=False).size().unstack(fill_value=0).to_string())
q=D[(D.why=='cluster ok')]; print('cluster ok rows',len(q),{t:int((q[t]>.4).sum()) for t in('d0','d3','d5')},'unmatched',int(q.d0.isna().sum()))
