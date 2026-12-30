import pandas as pd,numpy as np; pd.set_option('display.width',250); H=__import__('os').environ['SINS_SCRATCH']+'/bud/ok/'
F=pd.read_csv(H+'fn.csv.gz',keep_default_na=False,na_values=['nan','']); P=pd.read_csv(H+'fp.csv.gz'); GT={'dev':12469,'unseen':15832}
F['set']=np.where(F.w.str.match('^(0_|10_|16_)'),'dev','unseen'); P['set']=np.where(P.w.str.match('^(0_|10_|16_)'),'dev','unseen')
mv=F.state=='dynamic'
def k(r):
    m='mover' if r.state=='dynamic' else 'still'; v='in view' if r.fov else 'out of view'
    if r.off==r.off: c='published box 1-2.5 m off'
    elif r.swal: c='inside / beside the box of another agent'
    elif isinstance(r.trs,str) and r.trs: c='track there, '+('static' if r.trs=='static' else 'unpublished '+r.trs)
    elif r.ded==r.ded: c='3D box, no track'
    else: c='no 3D box, '+('<8 pts' if r.npts<8 else '8-20 pts' if r.npts<20 else '>=20 pts')
    return m+' '+v,c
F[['who','cause']]=[k(r) for r in F.itertuples()]
F.to_csv(H+'fn2.csv.gz',index=False)
for s in ('unseen','dev'): q=F[F.set==s]; t=q.pivot_table(index='cause',columns='who',values='t',aggfunc='size',fill_value=0); t['all']=t.sum(axis=1); t['MOTA pts']=(100*t['all']/GT[s]).round(1); print(s); print(t.sort_values('all',ascending=False).to_string())
print(F.pivot_table(index='cls',columns='set',values='t',aggfunc='size',fill_value=0).sort_values('unseen',ascending=False).to_string())
def kp(r):
    if r.near<=1.0 or r.cont>0: return 'second box on an agent already found' if r.near_matched or r.cont>0 else 'box on agent (assign)'
    if r.near<=2.5 and not r.near_matched: return 'box 1-2.5 m off a missed agent'
    if r.near<=2.5: return 'beside an agent already found'
    return 'on nothing annotated'
P['cause']=[kp(r) for r in P.itertuples()]; P.to_csv(H+'fp2.csv.gz',index=False)
for s in ('unseen','dev'): t=P[P.set==s].pivot_table(index='cause',columns='state',values='t',aggfunc='size',fill_value=0); t['all']=t.sum(axis=1); t['MOTA pts']=(100*t['all']/GT[s]).round(1); print(s); print(t.sort_values('all',ascending=False).to_string())
print(F.groupby(['set','w','who']).size().unstack(fill_value=0).to_string())
