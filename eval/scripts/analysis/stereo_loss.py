import re,json,numpy as np
from pathlib import Path
B=Path.home()/'datasets_SINS/derived/sins_final/dev'; T0=[]
def loss(L):
    t=(L/'det.log').read_text(errors='replace')
    ts=[float(x) for x in re.findall(r'\[INFO\] \[([\d.]+)\] \[preprocessing_node\]: \[stereo_camera\] camera timing',t)]
    return 1-50*(len(ts)-1)/(10*(ts[-1]-ts[0])) if len(ts)>1 else float('nan')
for f,arms,W,K in(('pairsplit2_aw',('G0','PS2'),'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(),5),('pairsplit2_new_aw',('G0','PS2'),'2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(),3)):
  X=[];Y=[]
  for a in arms:
    for w in W:
      l=[];e=[]
      for k in range(1,K+1):
        L=[p for p in (B/f/'coda'/a/f'{w}_r{k}').iterdir() if p.name.endswith('_logs')][0]; l.append(100*loss(L))
        t=a if k==1 else f'{a}r{k}'; m=json.load(open(f'eval/results/dev/{f}/e4/{a}/e3/{t}_{w}.json'))['metrics']['full']; e.append(m['fp']+m['fn']+m['idsw'])
      l=np.array(l);e=np.array(e,float); print(f,a,w,'loss%',l.round(1),'err',e.astype(int))
      ok=~np.isnan(l); X+=list(l[ok]-l[ok].mean()); Y+=list((e[ok]-e[ok].mean())/max(e[ok].std(),1)); T0+=list(l[ok])
  X=np.array(X);Y=np.array(Y); r=np.corrcoef(X,Y)[0,1]; rng=np.random.default_rng(0); p=np.mean([np.corrcoef(rng.permutation(X),Y)[0,1]>=r for _ in range(4000)]); print('##',f,'n',len(X),'corr(loss,err within arm+window)',round(r,2),'perm p',p)
T0=np.array(T0); print('loss% all: median',np.median(T0).round(1),'p90',np.percentile(T0,90).round(1),'max',T0.max().round(1),'share >5%',(T0>5).mean().round(2))
