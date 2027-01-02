import sys,runpy,os; A=sys.argv[1:]; sys.argv=['x','moving','/dev/null']; os.chdir('/home/duccio/Desktop/jo_sim_sins')
M=runpy.run_path('eval/scripts/forelab/stops_score.py',run_name='lib'); import numpy as np,pandas as pd
S,gb,F=M['S'],M['gb'],M['frames']
for z in A:
    k,run=z.split(':'); s=S[int(k)]; print('=== stop',k,run,'person',s['i'])
    for a in ('off','H'):
        L=pd.read_csv(f'/home/duccio/sins_scratch/flreplay/ab9/{run}_forelab_moving/{a}.csv',on_bad_lines='skip',low_memory=False,usecols='t id x y ox oy confirmed matched speed dyn_ticks cls status fov sz'.split()); f=F/1e9; t0=s['t0']; T=[t for t in F if t0-12<t/1e9<t0+s['dur']]; out=[]; last=None
        for t in T:
            g=gb[t]; g=g[g.track_id==s['i']]
            if g.empty: continue
            px,py=g.x.iloc[0],g.y.iloc[0]; n=L[(L.t-t/1e9).abs()<.05]; n=n[n.matched==1]; d=np.hypot(n.ox-px,n.oy-py); o=n[d<.6].assign(d=d[d<.6]).sort_values('d'); key=tuple((int(r.id),r.cls,r.status) for r in o.itertuples())
            if key!=last: out.append(f"  {t/1e9-t0:+.1f} "+' | '.join(f"#{int(r.id)} {r.cls} {r.status} d{r.d:.2f} v{r.speed:.2f} dyn{int(r.dyn_ticks)} h{r.sz:.1f} fov{int(r.fov)}" for r in o.itertuples())); last=key
        print(a); print('\n'.join(out[:45]))
