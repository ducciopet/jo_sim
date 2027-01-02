import pandas as pd,numpy as np,sys
H='/home/duccio/sins_scratch/'
for s,IN,A,W in (('coda dev',H+'codanat','RH',None),('coda 2/3/18',H+'codanat','RH',None),('forelab',H+'flreplay/ab6','RH',None)):
    D=pd.read_csv(f'{IN}/natural_blocked_{A}.csv'); dev=D.w.str.match(r'^(0|10|16)_'); D=D[dev] if s=='coda dev' else D[~dev] if 'coda' in s else D
    D=D[D.why=='disocclusion']; X=[]
    for (w,i),q in D.groupby(['w','id']):
        L=C.get((w,IN)) if 'C' in globals() else None
        if L is None:
            L=pd.read_csv(f'{IN}/{w}/{A}.csv',on_bad_lines='skip',low_memory=False,usecols='t id ox oy matched natural sx sy sz speed confirmed'.split()); L=L[L.matched==1]; L={k:g for k,g in L.groupby('id')}; C=globals().setdefault('C',{}); C[(w,IN)]=L
        g=L[i]; n=g.natural.values==1; st=np.zeros(len(g),int)
        for k in range(len(g)): st[k]=(st[k-1]+1 if k else 1) if n[k] else 0
        ix=np.searchsorted(g.t.values,q.t.values-1e-4); x,y,t=g.ox.values,g.oy.values,g.t.values
        for k,now in zip(ix,q.now):
            a=np.searchsorted(t,t[k]-2); net=np.hypot(x[k]-x[a],y[k]-y[a]); pa=np.hypot(np.diff(x[a:k+1]),np.diff(y[a:k+1])).sum(); X.append((now,st[k],g.speed.values[k],net/max(pa,1e-6),net/max(g.sx.values[k],g.sy.values[k]),max(g.sx.values[k],g.sy.values[k]),g.sz.values[k],np.std(g.sz.values[a:k+1]),t[k]-t[0],w,i))
    X=pd.DataFrame(X,columns='now streak v straight bodies long h hstd age w id'.split()); X=X[X.now.isin(['moving agent','nobody'])]; print('==',s); print(X.groupby('now')[['streak','v','straight','bodies','long','h','hstd','age']].quantile([.1,.25,.5,.75,.9]).round(2).unstack().T.to_string())
    for n,m in (('streak>=10',X.streak>=10),('streak>=20',X.streak>=20),('straight>=.9',X.straight>=.9),('straight>=.8 & bodies>=2',(X.straight>=.8)&(X.bodies>=2)),('streak>=10 & straight>=.8',(X.streak>=10)&(X.straight>=.8))): print(n,X[m].groupby('now').size().to_dict(),'tracks',X[m].drop_duplicates(['w','id','now']).groupby('now').size().to_dict())
