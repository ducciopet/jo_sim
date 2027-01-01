import sys,os,runpy; from pathlib import Path
J=Path.cwd(); O=sys.argv[1]; r=sys.argv[2]; sys.argv=['x','moving','/dev/null']; M=runpy.run_path('eval/scripts/forelab/stops_score.py',run_name='lib')
import numpy as np,pandas as pd; from harness.ros_io import load_obstacles
G={}
for a in('off','on'):
    L=pd.read_csv(f'{O}/ab/{r}/{a}.csv',on_bad_lines='skip',low_memory=False); L=L[(L.confirmed==1)&(L.matched==1)&L.status.isin(['dynamic'])]
    f=M['frames']/1e9; k=np.clip(np.searchsorted(f,L.t),1,len(f)-1); k=np.where(abs(f[k]-L.t)<abs(f[k-1]-L.t),k,k-1); L['k']=k; L=L[abs(f[k]-L.t)<.06]
    L['d']=[np.hypot(*(M['allp'][M['frames'][j]]-(x,y)).T).min() for j,x,y in zip(L.k,L.x,L.y)]; G[a]=L
off,on=G['off'],G['on']; F=on[on.d>1]; F0=off[off.d>1]; key=set(zip(F0.k,F0.x.round(1),F0.y.round(1))); N=F[[ (k,round(x,1),round(y,1)) not in key for k,x,y in zip(F.k,F.x,F.y)]]
print(r,'dynamic rows on nobody off',len(F0),'on',len(F),'new',len(N),'| with a class: off',int((F0.cls!='-').sum()),'on',int((F.cls!='-').sum()),'| new in view',round(N.fov.mean(),2))
print(' new: size l w h median',N.sx.median(),N.sy.median(),N.sz.median(),'speed',N.speed.median(),'pm_frac<.5 share',round(((N.pm_frac>=0)&(N.pm_frac<.5)).mean(),2),'dist to nearest person quantiles',N.d.quantile([.1,.5,.9]).round(1).tolist())
g=N.groupby('id').agg(n=('k','size'),x=('x','median'),y=('y','median'),l=('sx','median'),w=('sy','median'),h=('sz','median'),d=('d','median'),fov=('fov','mean'),v=('speed','median')).sort_values('n',ascending=False); print(' tracks',len(g),'; biggest'); print(g.head(8).round(2).to_string())
