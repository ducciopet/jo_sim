# misses of confirmed tracks (code as before, coda_v22cr) that the change would hold in place: how fast was the annotated agent under the track, and which proof was missing
import sys,csv,numpy as np,pandas as pd; from multiprocessing import Pool; S=__import__('os').environ['FRAG']
def one(w):
    d=pd.read_csv(f'{S}/dbg_{w}/t.csv',on_bad_lines='skip',low_memory=False); g=pd.read_csv(__import__('os').environ['SINS_DERIVED']+f'/scan80_root/derived/coda_windows/coda{w}_gt.csv',keep_default_na=False); g=g[g['class']!='']; G={i:q[['t_ns','x','y']].astype(float).to_numpy()*[1e-9,1,1] for i,q in g.groupby('track_id')}; cl=g.groupby('track_id')['class'].first(); o=[]
    for i,q in d.groupby('id'):
        q=q.sort_values('t'); q=q.assign(lost=(q.matched==0)&(q.hits>=2)); m=q[q.matched==1]
        for t0,h in q[q.lost].groupby((q.matched==1).cumsum()):
            b=q.loc[:h.index[0]]; b=b[b.matched==1]
            if not len(b): continue
            b=b.iloc[-1]; mv=''; best=9
            for k,P in G.items():
                j=np.searchsorted(P[:,0],b.t)
                if 0<j<len(P) and P[j,0]-P[j-1,0]<.35:
                    f=(b.t-P[j-1,0])/(P[j,0]-P[j-1,0]); x=P[j-1,1:]*(1-f)+P[j,1:]*f; r=np.hypot(*(x-[b.ox,b.oy]))
                    if r<best and r<1: best=r; a=np.searchsorted(P[:,0],b.t+1); a=min(a,len(P)-1); c=max(0,np.searchsorted(P[:,0],b.t-1)); v=np.hypot(*(P[a,1:]-P[c,1:]))/max(.3,P[a,0]-P[c,0]); mv='moving' if v>.3 else 'still'; kk=cl[k]
            o.append(dict(w=w,id=i,n=len(h),who=mv+' '+('person' if mv and kk=='Pedestrian' else 'other') if mv else 'nothing',status=b.status,left=b.left_ok,cons=b.cons_ok,hits=int(b.hits),speed=b.speed))
    return o
W=sys.argv[1:]
with Pool(5) as p: X=pd.DataFrame(sum(p.map(one,W),[]))
X['held']=(X.status!='dynamic')&~((X.left==1)&(X.cons==1)); X['proof']=np.where(X.left==0,'at birth spot',np.where(X.cons==0,'path disagrees','ok')); X['age']=pd.cut(X.hits,[0,5,10,30,1e9],labels=['<=5','6-10','11-30','>30'])
print(X.groupby(['who','held']).agg(gaps=('n','size'),scans=('n','sum')).unstack(fill_value=0).to_string()); q=X[(X.who=='moving person')]; print(q.groupby(['held','proof','status','age'],observed=True).agg(gaps=('n','size'),scans=('n','sum'),v=('speed','median')).to_string()); X.to_csv(S+'/who.csv.gz',index=False)
