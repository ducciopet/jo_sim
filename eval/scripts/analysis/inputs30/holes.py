import glob,os,numpy as np,pandas as pd
for d in ('scan80_root/derived/coda_windows','coda_windows'):
    print('==',d)
    for f in sorted(glob.glob(f'/home/duccio/datasets_SINS/derived/{d}/coda*_gt.csv')):
        g=pd.read_csv(f,keep_default_na=False); t=np.unique(g.t_ns.astype(np.int64))/1e9; grid=np.arange(t[0],t[-1]+1e-9,.1); i=np.searchsorted(t,grid,side='right')-1; n=np.minimum(abs(grid-t[i]),abs(grid-t[np.minimum(i+1,len(t)-1)])); dt=np.diff(t); h=[(round(t[k]-t[0],1),round(dt[k],1)) for k in np.where(dt>.15)[0]]
        print(f'{os.path.basename(f)[4:-7]:7s} annotated scans {len(t):4d} grid {len(grid):4d} grid instants with no annotation within 50 ms: {(n>.05).sum():4d} | holes (start s, length s): {h[:8]}')
