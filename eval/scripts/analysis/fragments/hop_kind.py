import numpy as np,pandas as pd; H=__import__('os').environ['HOP']; pd.set_option('display.width',220)
R=pd.read_csv(H+'rows.csv.gz'); X=pd.read_csv(H+'hops.csv.gz'); X=X[(X.agent!='same')&(X.hits>2)]
X['t3']=X.t.round(3); L=[]
for r in R[R.hop.str.contains('later')].itertuples():
    q=X[(X.w==r.w)&(X.id==r.id)&(X.t<=r.t)]; h=q.sort_values('t').iloc[-1]; L.append((r.w,r.id,r.ok,r.state,r.t-h.t,h.status,h.hits,h.d,h.gap,h.v,h.drift,h.old_there,h.vpred,h.agent,len(q)))
Y=pd.DataFrame(L,columns='w id ok state since before hits d gap v drift old_there vpred agent nhops'.split())
Y['before']=np.where(Y.before=='dynamic','dynamic',np.where(Y.before=='potentially_dynamic','pd','static/unconf')); Y['gapc']=pd.cut(Y.gap,[0,.15,.5,1,99],labels=['next scan','<=0.5 s','<=1 s','>1 s']); Y['how']=np.where(Y.drift>.5*Y.d,'prediction carried it','box jumped')
f=lambda c:Y.groupby(c,observed=True).ok.agg(false=lambda s:(~s).sum(),right='sum').join(Y.drop_duplicates(['w','id']+c).groupby(c,observed=True).size().rename('tracks')).to_string()
for c in (['before'],['before','gapc'],['before','how'],['before','old_there'],['before','state']): print(f(c),'\n')
Z=R[R.hop.str.contains('later')]; b=R.merge(Z.groupby(['w','id']).size().rename('z').reset_index(),on=['w','id']); b['when']=np.where(b['last']<0,'before the first hop','after'); print(b.groupby(['when','ok']).size().unstack())
q=X.assign(still=X.status!='dynamic'); print('allowed step at a match: hop distance beyond the prediction, still tracks:',np.round(np.percentile((q[q.still].d-q[q.still].drift).clip(0),[50,75,90,99]),2))
print(q.groupby('still').agg(n=('d','size'),old_there=('old_there','mean'),gap=('gap','median')))
