#!/usr/bin/env python3
"""PS2 (selective pair split, sins 1d90c75 coda_v8ps2) vs G0 (same binary, coda_v4slg), Alienware, CODa dev 9 windows x5 (22/12).
Counts, state F1, window-level test (windows are the independent units, not the 45 pairs), latency, cuts per run.
Input: results/dev/pairsplit2_aw + manifests and det.log of the runs. -> results/dev/pairsplit2_aw/verdict.json"""
import json, re, itertools, statistics as st
from pathlib import Path
N=Path('/home/duccio/datasets_SINS/derived/sins_final/dev/pairsplit2_aw/coda'); R=Path('eval/results/dev/pairsplit2_aw/coda')
WS=['w1','w2','w3','10_w1','10_w2','10_w3','10_w4','10_w5','16_w1']; K=range(1,6); A=['G0','PS2']
t=lambda a,k:a if k==1 else f'{a}r{k}'
J=lambda a,v,w,k:json.load(open(R/a/v/f'{t(a,k)}_{w}.json'))['metrics']['full']
err=lambda m:m['fp']+m['fn']+m['idsw']; out={}
for v in ('e3','e3/test'):
  for a in A:
    c=[{x:sum(J(a,v,w,k)[x] for w in WS) for x in ('fp','fn','idsw','num_gt')} for k in K]
    m=[100*(1-(x['fp']+x['fn']+x['idsw'])/x['num_gt']) for x in c]
    out[f'{v}|{a}']=dict({x:st.mean(y[x] for y in c) for x in c[0]},mota=st.mean(m),mota_reps=m)
    print(v,a,{x:round(y,1) for x,y in out[f'{v}|{a}'].items() if x!='mota_reps'},'reps',[round(x,1) for x in m])
for v in ('state','pdprev'):
  for a in A:
    f={c:[] for c in ('dynamic','potentially_dynamic')}
    for k in K:
      C={}
      for w in WS:
        for g,row in J(a,v,w,k)['confusion'].items():
          for p,n in row.items(): C[g,p]=C.get((g,p),0)+n
      for c in f:
        tp=C.get((c,c),0); r=sum(n for (g,p),n in C.items() if g==c); q=sum(n for (g,p),n in C.items() if p==c); f[c].append(200*tp/(r+q))
    out[f'F1 {v}|{a}']={c:st.mean(x) for c,x in f.items()}; print('F1',v,a,{c:round(st.mean(x),1) for c,x in f.items()})
d={w:st.mean(err(J('PS2','e3',w,k))-err(J('G0','e3',w,k)) for k in K) for w in WS}; x=list(d.values()); s=sum(x)
p=sum(sum(e*y for e,y in zip(sg,map(abs,x)))<=s+1e-9 for sg in itertools.product((1,-1),repeat=9))/512
out['window_mean_delta']=d; out['window_signflip_p_one_sided']=p
print('mean error delta per window',{w:round(y,1) for w,y in d.items()},'better',sum(y<0 for y in x),'/9 sign-flip p',round(p,4))
g=sum(J('G0','e3',w,1)['num_gt'] for w in WS)
for q in WS:
  gg=sum(J('G0','e3',w,1)['num_gt'] for w in WS if w!=q); print('  gain without',q,round(-100*(s-d[q])/gg,2))
for a in A:
  L=[json.load(open(N/a/f'{w}_r{k}/manifest.json')) for w in WS for k in K]
  if a=='G0': print('latency_ms example',L[0]['latency_ms'],'flags',L[0]['flags'])
  print(a,'load gate',{z:[m['load_gate'] if isinstance(m['load_gate'],str) else str(m['load_gate']) for m in L].count(z) for z in {str(m['load_gate']) for m in L}},'max drop %',max(max(m['dropped_pct'].values()) for m in L),'n flagged',sum(bool(m['flags']) for m in L))
  for key in L[0]['latency_ms']:
    y=[m['latency_ms'][key] for m in L]
    if isinstance(y[0],dict):
      out[f'lat {a} {key}']={z:st.median(i[z] for i in y) for z in y[0] if isinstance(y[0][z],(int,float))}
    elif isinstance(y[0],(int,float)): out[f'lat {a} {key}']=st.median(y)
    print('  latency',a,key,out.get(f'lat {a} {key}'))
cut={}
for w in WS:
  c=[]
  for k in K:
    z=re.findall(r'pair split: (\d+) of (\d+)',next((N/'PS2'/f'{w}_r{k}').glob('*_logs/det.log')).read_text(errors='replace')); c.append(int(z[-1][0]) if z else 0)
  cut[w]=c
out['cuts']=cut; print('cuts per run',cut); json.dump(out,open(R.parent/'verdict.json','w'),indent=1)
