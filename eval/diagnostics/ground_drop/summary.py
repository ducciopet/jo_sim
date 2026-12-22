import pandas as pd,numpy as np,sys
tag=sys.argv[1]; D=pd.concat([pd.read_csv(f'/scr/gg/{w}.{tag}.csv',names='t id e fov'.split()).assign(w=w) for w in 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split()])
D['hi']=D.e>.4; D['lo']=D.e<-.3; print('ground - annotated feet [m]; hi = ground > 0.4 above feet, lo = > 0.3 below; nan',D.e.isna().sum())
print(D.groupby('w').agg(n=('e','size'),med=('e','median'),p10=('e',lambda v:v.quantile(.1)),p90=('e',lambda v:v.quantile(.9)),hi=('hi','mean'),lo=('lo','mean')).round(3).to_string())
q=D[D.w=='16_w1']; print(q[q.id.isin([24,35,37,17,41,40,7,42])].groupby('id').agg(n=('e','size'),med=('e','median'),hi=('hi','mean')).round(2).to_string())
q=q[(q.id==24)]; q=q.assign(s=(q.t-q.t.min()).round()); print('id 24 by 5 s',q.groupby(q.s//5*5).e.median().round(2).to_dict())
