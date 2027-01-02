import pandas as pd, numpy as np
D=pd.read_pickle('/home/duccio/sins_scratch/class_kept.pkl')
# full evidence history needed: rebuild from logs
import re; from pathlib import Path
E=re.compile(r"evidence #(\d+) t=([\d.]+) src=(\w+)"); Q=re.compile(r"decay #(\d+) .* in_fov=(\d) reliable=(\d)"); out=[]
for run,q in D[D.place=='1 out of view'].groupby('run'):
    H={}; last=None; K={}
    for l in open(f'/home/duccio/sins_scratch/flreplay/ab10/{run}/off.log',errors='ignore'):
        if '[lifecycle]' not in l: continue
        m=E.search(l)
        if m: last=(int(m[1]),round(float(m[2]),3),m[3]); continue
        m=Q.search(l)
        if m and last and last[0]==int(m[1]):
            i,t,s=last; h=H.setdefault(i,[0,0,0,0]); 
            if m[3]=='1': h[0]+=1; h[1]+=s in('leaf','projection'); h[2]+=s=='leaf'
            K[(i,t)]=tuple(h); last=None
    for i,t,w,c in zip(q.id,q.tk,q['where'],q.cls): out.append((run,i,w)+K.get((i,t),(-1,)*4)[:3])
O=pd.DataFrame(out,columns='run id where looks seen leaf'.split()); O['share']=O.seen/O.looks.clip(lower=1)
for c,b in (('looks',[-2,0,3,10,30,1e9]),('seen',[-2,0,1,2,5,10,30,1e9]),('share',[-.1,.01,.2,.35,.5,.65,.8,1])):
    O['b']=pd.cut(O[c],b); print(c); print((O.groupby(['where','b'],observed=True).size().unstack(0,fill_value=0)).to_string())
print(O[['where','run','id']].drop_duplicates().groupby('where').size())
