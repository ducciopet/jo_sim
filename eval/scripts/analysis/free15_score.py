"""A/B BH (coda_v14bh) vs FB (coda_v15fb), 108 runs of 24/12: errors FP+FN+IDSW per window and rep, rule of the chain header, latency from the manifests."""
import json, glob, statistics as st
from collections import Counter
R='eval/results/dev/free15_aw'; N='/home/duccio/datasets_SINS/derived/sins_final/dev/free15_aw/coda'
DEV='w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); NEW='2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
def load(s,a,w,k):
    j=json.load(open(f'{R}/{s}/{a}/e3/{a if k==1 else f"{a}r{k}"}_{w}.json')); return j
def find(j):
    m=j['metrics']['full']; return dict(FP=m['fp'],FN=m['fn'],IDSW=m['idsw'],GT=m['num_gt'],D_FN=m['confusion']['dynamic']['missed'],D_FP=m['fp_by_state'].get('dynamic',0),PDasD=m['confusion']['potentially_dynamic']['dynamic'],DasPD=m['confusion']['dynamic']['potentially_dynamic'])
for s in ('e4','e3'):
    print('=====',s)
    for name,W in (('dev',DEV),('unseen',NEW)):
        c=Counter(); tot={a:Counter() for a in ('BH','FB')}; rep={a:[] for a in ('BH','FB')}
        for w in W:
            row=[]
            for k in (1,2,3):
                e={}
                for a in ('BH','FB'):
                    m=find(load(s,a,w,k)); e[a]=m['FP']+m['FN']+m['IDSW']
                    for q in m: tot[a][q]+=m[q]
                d=e['FB']-e['BH']; c['better' if d<0 else 'worse' if d>0 else 'equal']+=1; row.append((e['BH'],e['FB'],d))
            print(f'{name:7}{w:6}',' '.join(f'{b:5}->{f:5} ({d:+4})' for b,f,d in row),' sum',sum(r[2] for r in row))
        print(name,dict(c),{a:dict(t) for a,t in tot.items()})
        for a,t in tot.items():
            if t['GT']: print('  ',a,'MOTA %.2f'%(100*(1-(t['FP']+t['FN']+t['IDSW'])/t['GT'])))
M=[json.load(open(f)) for f in glob.glob(N+'/*/*/manifest.json')]
print(len(M),Counter((m['profile'],m['profile_md5'],m['sins_commit'],m['jo_sim_commit'],m['load_gate'],m['rerun_needed'],str(m['flags'])) for m in M),'max dropped',max(max(m['dropped_pct'].values()) for m in M))
for p in ('coda_v14bh','coda_v15fb'):
    x=[m['latency_ms'] for m in M if m['profile']==p]
    print(p,'median of medians',st.median(i['median'] for i in x),'range',min(i['median'] for i in x),max(i['median'] for i in x),'| p90 median',st.median(i['p90'] for i in x),'max',max(i['p90'] for i in x),Counter(i['median']//10*10 for i in x))
