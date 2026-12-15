import sys
from pathlib import Path
sys.path[:0]=['eval','eval/scripts/analysis']
import idsw_diag as D, vm_diag as V
import pandas as pd
from concurrent.futures import ProcessPoolExecutor
D.N=Path(D.NR)/'derived/sins_final/dev/vehmem2/coda'
_a=D.args_e3
def a2(w,run):
    A=_a(w,run); A.pd_prev_observable=True; return A
D.args_e3=a2
if __name__=='__main__':
    with ProcessPoolExecutor(4) as ex: res=list(ex.map(V.one,[(w,k) for w in ['w1','w2','w3'] for k in (1,2,3)]))
    lost=pd.DataFrame([x for l,_ in res for x in l]); fp=pd.DataFrame([x for _,f in res for x in f])
    print('lost rows per rep by window/class/moving/fov'); print((lost.groupby(['w','cls','moving','fov']).size()/3).round(1).to_string())
    print('near box len (lost):'); print(lost.near_len.describe().round(2).to_string()); print('no VM box within 3 m: %.0f%%'%(100*lost.near_d.isna().mean()))
    print('top gids:'); print((lost.groupby(['w','gid','cls']).size()/3).sort_values(ascending=False).head(10).round(1).to_string())
    print('VM-only FP per rep by window:', (fp.groupby('w').size()/3).round(1).to_dict(), ' len>3 m %.0f%%'%(100*(fp.len>3).mean()))
    lost.to_csv('eval/results/dev/vehmem2/pdprev_seq0_lost.csv',index=False)
