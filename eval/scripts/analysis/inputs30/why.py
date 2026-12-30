# movers with a track called static: which check, age of the track, what the agent was before. Log of the replayed tracker, by position
import pandas as pd,numpy as np,os; from multiprocessing import Pool; pd.set_option('display.width',250); S=__import__('os').environ['SINS_SCRATCH']+'/'; H=S+'bud/'
F=pd.read_csv(H+'fn2.csv.gz',keep_default_na=False,na_values=['nan','']); F=F[(F.cause=='track there, static')&(F.state=='dynamic')]
def one(w):
    f=f'{S}frag/dbg_{w}/t.csv'
    if not os.path.exists(f): return []
    L=pd.read_csv(f,on_bad_lines='skip',low_memory=False); L=L[(L.matched==1)|(L.hits==1)]; by={t:g for t,g in L.groupby('t')}; ts=np.array(sorted(by)); fi=L.groupby('id').t.min(); fd=L[L.status=='dynamic'].groupby('id').t.min(); R=[]
    for r in F[F.w==w].itertuples():
        T=by[ts[np.argmin(abs(ts-r.t))]]; d=np.hypot(T.ox-r.x,T.oy-r.y); q=T[d<=np.maximum(1.,T[['sx','sy']].max(axis=1)/2)]
        if q.empty: R.append((w,r.gid,r.cls,r.t,r.fov,'no track in replay',0,0,0,0,0,0,'')); continue
        s=q[~q.status.isin(['dynamic','potentially_dynamic'])]
        if s.empty: R.append((w,r.gid,r.cls,r.t,r.fov,'dynamic in replay',0,0,0,0,0,0,'')); continue
        c=s.loc[d[s.index].idxmin()]; a=c.t-fi[c.id]
        y=('not confirmed' if not c.confirmed else 'slow' if not c.speed_ok else 'birth spot' if not c.left_ok else 'consistency' if not c.cons_ok else 'point veto' if 0<=c.pm_frac<.5 and not c.motion_ev else 'unsteady' if not c.motion_ev else 'disocclusion' if c.disocc else 'size gate' if not c.size_ok and not c.large_travel else 'waiting' if c.dyn_ticks<c.confirm_ticks else 'other')
        R.append((w,r.gid,r.cls,r.t,r.fov,y,a,c.hits,c.speed,max(c.sx,c.sy),c.sz,c.id,c.id in fd.index and fd[c.id]<c.t))
    return R
with Pool(9) as p: X=pd.DataFrame(sum(p.map(one,F.w.unique()),[]),columns='w gid cls t fov why age hits speed L h id was_dyn'.split())
X['set']=np.where(X.w.str.match('^(0_|10_|16_)'),'dev','unseen'); X.to_csv(H+'why.csv.gz',index=False); N={'dev':12469,'unseen':15832}
for s in ('unseen','dev'):
    q=X[X.set==s]; print(s,len(q)); a=q.groupby('why').agg(rows=('t','size'),agents=('gid',lambda g:len(set(zip(q.loc[g.index,'w'],g)))),age=('age','median'),age90=('age',lambda v:v.quantile(.9)),L=('L','median'),h=('h','median'),speed=('speed','median')); a['pts']=100*a.rows/N[s]; a['age<1s']=q[q.age<1].groupby('why').size(); a['ped']=q[q.cls=='Pedestrian'].groupby('why').size(); print(a.sort_values('rows',ascending=False).round(2).to_string())
    print('track age when missed',pd.cut(q[q.hits>0].age,[-1,.5,1,2,4,99]).value_counts().sort_index().to_dict())
