import sys,json,subprocess,os,glob
from pathlib import Path
import numpy as np
sys.path.insert(0,'eval/scripts/analysis'); import rescore_e4 as E
E.index(); L=E.D/'sins_latency_laptop/coda_new'; N=E.D/'sins_rerun_deadstereo_23dec/latency'; tot=np.zeros(2); g=0; dd=[]
for w in '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split():
    p=(N if w=='3_w2' else L)/f'{w}_r1'; r=[x for x in p.iterdir() if x.is_dir() and not x.name.endswith('_logs')][0]
    s=[json.load(open(f'eval/results/rescore_23dec/joint/unseen_sins/e3/{t}_{w}.json')) for t in('S2','S2r2','S2r3')]
    c=dict(s[0]['config']); c['run']=str(r); o=Path(f'/tmp/claude-1000/s/296641676891/scratchpad/lat_{w}.json')
    q=subprocess.run(E.command(c,'joint',o),capture_output=True,text=True,env=dict(os.environ,CODA_EVAL_CACHE=str(E.J/'bags/rescore_cache'))); assert q.returncode==0,q.stderr[-300:]
    e=lambda m:m['fp']+m['fn']+m['idsw']; m=json.load(open(o))['metrics']['merged']
    s=[x for x in s if 'rerun_dead' not in x['config']['run']]; h=np.mean([e(x['metrics']['merged']) for x in s]); G=m['num_gt']
    tot+=[e(m),h]; g+=G; dd.append(100*(h-e(m))/G); print(w,'LOQ %.2f punk %.2f  reps %s'%(100*(1-e(m)/G),100*(1-h/G),[round(100*(1-e(x['metrics']['merged'])/G),1) for x in s]))
print('pooled LOQ %.2f original %.2f'%tuple(100*(1-tot/g)),'mean diff %.2f, LOQ better %d/9'%(np.mean(dd),sum(x>0 for x in dd)))
