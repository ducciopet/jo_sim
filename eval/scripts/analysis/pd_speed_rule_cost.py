"""PD rows on still and on moving agents, by the track own speed: what a rule "PD only below the speed threshold" would cost. usage (evaluation container): pd_speed_rule_cost.py <replays dir, <window>/A/t.csv>"""
import sys,pandas as pd,numpy as np; from scipy.optimize import linear_sum_assignment
D='/home/duccio/datasets_SINS/derived'; P=sys.argv[1]
for S,W in {'dev':'0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1'.split(),'val':'2_s1 2_s2 2_s3 2_s4 3_s1 3_s2 18_s1 18_s2 18_s3'.split()}.items():
    R=[]
    for w in W:
        g=pd.read_csv(f"{D}/{'scan80_root' if S=='val' else 'frontcal_root'}/derived/coda_windows/coda{w}_gt.csv",keep_default_na=False); g=g[g.x!=''].astype({'x':float,'y':float,'range':float}).sort_values('t_ns'); g['t']=g.t_ns/1e9
        def v(q): t=q.t.to_numpy(); a,b=np.minimum(t+.5,t[-1]),np.maximum(t-.5,t[0]); return pd.Series(np.hypot(*(np.interp(a,t,q[k])-np.interp(b,t,q[k]) for k in 'xy'))/np.maximum(a-b,.3),index=q.index)
        g['v']=pd.concat([v(q) for _,q in g.groupby('track_id')]); g=g[(g.range<20)&(g.range>1.2)]; r=pd.read_csv(f'{P}/{w}/A/t.csv'); r=r[r.status.isin(['dynamic','potentially_dynamic'])]; by=dict(tuple(r.groupby('t'))); ts=np.array(sorted(by))
        for t,q in g.groupby('t'):
            k=ts[np.argmin(abs(ts-t))]
            if abs(k-t)>.02: continue
            p=by[k]; M=np.hypot(q.x.to_numpy()[:,None]-p.x.to_numpy(),q.y.to_numpy()[:,None]-p.y.to_numpy()); i,j=linear_sum_assignment(np.where(M<=1,M,1e3))
            R+=[(q.v.iloc[a],p.speed.iloc[b],p.cls.iloc[b]!='-') for a,b in zip(i,j) if M[a,b]<=1 and p.status.iloc[b]=='potentially_dynamic']
    R=pd.DataFrame(R,columns=['v','s','c']); R['agent']=np.where(R.v<.3,'still','moving')
    print(S,'PD rows by class and own speed above x'); print(R.groupby(['c','agent']).s.agg(n='size',**{f'>{x}':(lambda x:lambda q:(q>=x).sum())(x) for x in(.25,.5,1.)}).to_string())
