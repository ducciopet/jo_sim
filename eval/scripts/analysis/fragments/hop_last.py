import numpy as np,pandas as pd; H=__import__('os').environ['HOP']; R=pd.read_csv(H+'rows.csv.gz'); X=pd.read_csv(H+'hops.csv.gz'); X=X[(X.agent!='same')&(X.hits>2)]
print(X[(X.w=='10_s3')&(X.id==391)][['hits','t','gap','d','status','old_there','drift']].head(6).to_string()); L=[]
for r in R[R.hop.str.contains('later')].itertuples():
    q=X[(X.w==r.w)&(X.id==r.id)&(X.t<=r.t)]; e=q[(q.old_there)&(q.status!='dynamic')]; L.append((r.w,r.id,r.ok,len(e)>0))
Y=pd.DataFrame(L,columns='w id ok ev'.split()); t=(Y.w=='10_s3')&(Y.id==391); print('rows after a hop of a not moving track that left its place occupied:'); print(Y[Y.ev].groupby('ok').size().to_dict(),'tracks',Y[Y.ev].drop_duplicates(['w','id']).shape[0],'| without the truck',Y[Y.ev&~t].groupby('ok').size().to_dict()); print(Y[Y.ev&~t].groupby(['w','ok']).size().unstack(fill_value=0).T.to_string())
