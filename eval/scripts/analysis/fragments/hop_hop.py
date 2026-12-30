# hops: consecutive matches of one track on boxes that do not touch, and faster than any agent or with the old object still there. dbg replays of coda_v22cr
import sys,os; sys.path.insert(0,__import__('os').environ['FRAG']); W=sys.argv[1:]; sys.argv=['x']; import mech,numpy as np,pandas as pd; from multiprocessing import Pool
def one(w):
    b=f'{mech.F}/dbg_{w}'; D=mech.rd(b+'/bag',['/in_none/det'])['/in_none/det']; tk=np.array(sorted(D)); d=pd.read_csv(b+'/t.csv',on_bad_lines='skip',low_memory=False)
    root='scan80_root'; g=pd.read_csv(__import__('os').environ['SINS_DERIVED']+f'/{root}/derived/coda_windows/coda{w}_gt.csv',keep_default_na=False); g=g[g['class']!='']; G={i:q[['t_ns','x','y']].astype(float).to_numpy()*[1e-9,1,1] for i,q in g.groupby('track_id')}
    def ag(t,x,y):
        best=(1.,'')
        for k,P in G.items():
            j=np.searchsorted(P[:,0],t)
            if 0<j<len(P) and P[j,0]-P[j-1,0]<.35: f=(t-P[j-1,0])/(P[j,0]-P[j-1,0]); r=np.hypot(*(P[j-1,1:]*(1-f)+P[j,1:]*f-[x,y])); best=min(best,(r,k),key=lambda e:e[0])
        return best[1]
    at=lambda t:D[tk[np.argmin(abs(tk/1e9-t))]]; o=[]; nm=0
    for i,q in d.groupby('id'):
        q=q.sort_values('t'); m=q[(q.matched==1)|(q.hits==1)].drop_duplicates('hits').to_dict('records'); allp=q.set_index('t')
        for k in range(1,len(m)):
            a,c=m[k-1],m[k]; nm+=1; r=np.hypot(a['ox']-c['ox'],a['oy']-c['oy']); reach=.5*(max(a['sx'],a['sy'])+max(c['sx'],c['sy']))
            if r<max(.5,reach): continue
            gap=c['t']-a['t']; still=[z for z in at(c['t']) if np.hypot(z[0]-a['ox'],z[1]-a['oy'])<max(.3,.5*max(a['sx'],a['sy']))]; pv=q[(q.t<c['t'])&(q.t>=a['t'])].iloc[-1]; aft=m[k:k+30]
            A,B=ag(a['t'],a['ox'],a['oy']),ag(c['t'],c['ox'],c['oy']); later=q[(q.t>=c['t'])&(q.matched==1)]
            o.append(dict(w=w,id=i,hits=int(c['hits']),t=c['t'],gap=gap,d=r,v=r/max(gap,.05),status=a['status'],fov=a['fov'],old_there=len(still)>0,agent='same' if A!='' and A==B else 'agent->other' if A!='' else 'thing->agent' if B!='' else 'thing->thing',drift=np.hypot(pv['x']-a['ox'],pv['y']-a['oy']),vpred=a['speed'],vafter=c['speed'],pub=(later.status.isin(['dynamic','potentially_dynamic'])).sum(),dyn=(later.status=='dynamic').sum(),conf=bool((later.confirmed==1).any())))
    return o,nm,w
if __name__=='__main__':
    with Pool(6) as p: Q=p.map(one,W,chunksize=1)
    X=pd.DataFrame(sum((q[0] for q in Q),[])); X.to_csv(__import__('os').environ['HOP']+'hops.csv.gz',index=False); print('matches',{q[2]:q[1] for q in Q},'hops',len(X))
    X['stage']=np.where(X.hits==2,'2nd obs',np.where(X.hits<=4,'3rd-4th',np.where(X.status=='dynamic','later, dynamic','later, not dynamic')))
    print(X.groupby(['stage','agent']).agg(n=('d','size'),d=('d','median'),gap=('gap','median'),v=('v','median'),v90=('v',lambda s:s.quantile(.9)),old_there=('old_there','mean'),drift=('drift','median'),vafter=('vafter','median'),confirmed=('conf','sum'),pub_scans=('pub','sum'),dyn_scans=('dyn','sum')).round(2).to_string())
    Y=X[(X.agent!='same')]; print(pd.cut(Y.v,[0,1,2.5,5,10,99]).value_counts().sort_index()); print(Y.groupby('w').size())
