"""A/B BH (coda_v14bh) vs SP (coda_v17sp), 108 runs of 25/12: errors FP+FN+IDSW per window and rep, rule of the header of chain_sampling17_aw.sh.
A rep that was rerun by run_final (dropped scans > 2%) counts with the rerun if selected.json says so; the flagged run is printed too."""
import json, glob, os, statistics as st
from collections import Counter
R='eval/results/dev/sampling17_aw'; N=os.path.expanduser('~/datasets_SINS/derived/sins_final/dev/sampling17_aw/coda'); ARMS=('BH','SP')
DEV='w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); NEW='2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
def use(a,w,k):
    f=f'{N}/{a}/{w}_r{k}/selected.json'; return '_rerun' if os.path.exists(f) and json.load(open(f))['use']=='rerun' else ''
def load(s,a,w,k,sfx):
    m=json.load(open(f'{R}/{s}/{a}/e3/{a if k==1 else f"{a}r{k}"}_{w}{sfx}.json'))['metrics']['full']
    return dict(FP=m['fp'],FN=m['fn'],IDSW=m['idsw'],GT=m['num_gt'],err=m['fp']+m['fn']+m['idsw'])
for s in ('e4','e3'):
    print('=====',s,'(no persistence)' if s=='e4' else '(with persistence)')
    for name,W in (('dev',DEV),('unseen',NEW)):
        c=Counter(); cw=Counter(); tot={a:Counter() for a in ARMS}; sums={a:Counter() for a in ARMS}
        for w in W:
            row=[]
            for k in (1,2,3):
                e={}
                for a in ARMS:
                    x=use(a,w,k); m=load(s,a,w,k,x); e[a]=m['err']; tot[a].update(m); sums[a][k]+=m['err']
                    if x: print('   rerun used:',a,w,f'r{k}','flagged run',load(s,a,w,k,'')['err'],'rerun',m['err'])
                d=e['SP']-e['BH']; c['better' if d<0 else 'worse' if d>0 else 'equal']+=1; row.append((e['BH'],e['SP'],d))
            q=sum(r[2] for r in row); cw['better' if q<0 else 'worse' if q>0 else 'equal']+=1
            print(f'{name:7}{w:6}',' '.join(f'{b:5}->{f:5} ({d:+4})' for b,f,d in row),' sum',q)
        print(name,'pairs',dict(c),'| not worse',27-c['worse'],'| windows',dict(cw))
        for a in ARMS:
            t=tot[a]; print('  ',a,{q:t[q] for q in ('FP','FN','IDSW','err')},'MOTA %.2f'%(100*(1-t['err']/t['GT'])),'err per rep',[sums[a][k] for k in (1,2,3)])
