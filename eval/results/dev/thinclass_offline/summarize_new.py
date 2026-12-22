import json,statistics as st
W='2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(); K=range(1,4); R='eval/results/dev/'
t=lambda a,k:a if k==1 else f'{a}r{k}'; e=lambda m:m['fp']+m['fn']+m['idsw']
for q,b in (('e4','e4'),('e3','coda')):
  for v in ('e3','e3/test','e3ib','state','pdprev'):
    A=lambda w,k:json.load(open(f"{R}pairsplit2_new_aw/{q}/PS2/{v}/{t('PS2',k)}_{w}.json"))['metrics']['full']; B=lambda w,k:json.load(open(f"{R}thinclass_offline/new_{q}/TC/{v}/{t('PS2',k)}_{w}.json"))['metrics']['full']
    g=sum(A(w,1)['num_gt'] for w in W); ma,mb=[st.mean(100*(1-sum(e(f(w,k)) for w in W)/g) for k in K) for f in (A,B)]
    d={w:[e(B(w,k))-e(A(w,k)) for k in K] for w in W}; x=[i for l in d.values() for i in l]
    print(q,v.ljust(8),f'MOTA {ma:.2f} -> {mb:.2f} ({mb-ma:+.2f})','better',sum(i<0 for i in x),'worse',sum(i>0 for i in x),'equal',x.count(0),{c:round(st.mean(sum(B(w,k)[c]-A(w,k)[c] for w in W) for k in K),1) for c in('fp','fn','idsw')})
    if v=='e3': print('   per window',d)
    if v in('state','pdprev'):
      for n,f in(('PS2',A),('TC',B)):
        o=[]
        for k in K:
          C={}
          for w in W:
            for i,r in f(w,k)['confusion'].items():
              for p,z in r.items(): C[i,p]=C.get((i,p),0)+z
          c='potentially_dynamic'; o.append(200*C[c,c]/(sum(z for (i,p),z in C.items() if i==c)+sum(z for (i,p),z in C.items() if p==c)))
        print('   PD F1',n,round(st.mean(o),2))
r=json.load(open(R+'thinclass_offline/new_e4/TC/removed.json')); print({n[:-5]:(v['outputs_removed'],len(v['tracks'])) for n,v in r.items()})
