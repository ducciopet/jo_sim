"""PS2 (pair split v2) vs G0 on the 9 unseen CODa windows x3, e4 and e3 (22/12): counts, state F1, window sign-flip, latency, cuts.
Run from the repo root. -> eval/results/dev/pairsplit2_new_aw/verdict.json"""
import json,re,statistics as st,itertools
from pathlib import Path
R=Path('eval/results/dev/pairsplit2_new_aw'); N=Path('/home/duccio/datasets_SINS/derived/sins_final/dev/pairsplit2_new_aw/coda')
W='2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(); K=(1,2,3); t=lambda a,k:a if k==1 else f'{a}r{k}'; out={}
sel=lambda a,w,k:(lambda p:'_rerun' if p.exists() and json.load(open(p))['use']=='rerun' else '')(N/a/f'{w}_r{k}/selected.json')
J=lambda q,v,a,w,k:json.load(open(R/q/a/v/f'{t(a,k)}_{w}{sel(a,w,k)}.json'))['metrics']['full']; e=lambda m:m['fp']+m['fn']+m['idsw']
for q in('e4','e3'):
  print(q,'num_gt test',sum(J(q,'e3/test','G0',w,1)['num_gt'] for w in W),'all',sum(J(q,'e3','G0',w,1)['num_gt'] for w in W))
  for a in('G0','PS2'):
    G=sum(J(q,'e3',a,w,1)['num_gt'] for w in W)
    o=out[f'{q}|{a}']={x:st.mean(sum(J(q,'e3',a,w,k)[x] for w in W) for k in K) for x in('fp','fn','idsw')}
    o['mota_reps']=[100*(1-sum(e(J(q,'e3',a,w,k)) for w in W)/G) for k in K]
    for v in('state','pdprev'):
      for c in('dynamic','potentially_dynamic'):
        f=[]
        for k in K:
          C={}
          for w in W:
            for g,r in J(q,v,a,w,k)['confusion'].items():
              for p,n in r.items(): C[g,p]=C.get((g,p),0)+n
          f.append(200*C.get((c,c),0)/(sum(n for (g,p),n in C.items() if g==c)+sum(n for (g,p),n in C.items() if p==c)))
        o[f'F1 {v} {c[:3]}']=st.mean(f)
    print(q,a,{x:([round(z,1) for z in y] if isinstance(y,list) else round(y,1)) for x,y in o.items()})
  d={w:st.mean(e(J(q,'e3','PS2',w,k))-e(J(q,'e3','G0',w,k)) for k in K) for w in W}; x=list(d.values()); s=sum(x)
  p=sum(sum(i*abs(y) for i,y in zip(g,x))<=s+1e-9 for g in itertools.product((1,-1),repeat=9))/512
  out[f'{q} windows']=d; out[f'{q} signflip p']=p; print(q,{w:round(y,1) for w,y in d.items()},'better',sum(y<0 for y in x),'signflip p',round(p,3))
for a in('G0','PS2'):
  M=[json.load(open(N/a/f'{w}_r{k}/manifest.json')) for w in W for k in K]
  out['lat '+a]=l={z:st.median(m['latency_ms'][z] for m in M) for z in('median','p90')}; print(a,l,'drop',max(max(m['dropped_pct'].values()) for m in M),'dates',min(m['date'] for m in M),max(m['date'] for m in M))
cuts={w:[int((re.findall(r'pair split: (\d+) of',next((N/'PS2'/f'{w}_r{k}').glob('*_logs/det.log')).read_text(errors='replace')) or [0])[-1]) for k in K] for w in W}; out['cuts']=cuts; print(cuts)
json.dump(out,open(R/'verdict.json','w'),indent=1)
