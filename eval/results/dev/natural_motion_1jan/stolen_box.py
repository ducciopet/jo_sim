import os,sys,runpy; sys.argv=['x','moving','/dev/null']; M=runpy.run_path('eval/scripts/forelab/stops_score.py',run_name='lib'); import numpy as np,pandas as pd
for run,stop,thief,own in(('PDoff2',5,3823,1022),('PDoff1',8,5541,3867)):
    L=pd.read_csv(f'{os.environ["O"]}/ab3/{run}_forelab_moving/off.csv',on_bad_lines='skip',low_memory=False); s=M['S'][stop]; g=M['gt'][M['gt'].track_id==s['i']]
    print('==',run,'stop',stop,'t rel | thief obs, matched, dist of its box from person | own track')
    for t in sorted(L[(L.t>s['t0']-5)&(L.t<s['t0']-0.5)].t.unique()):
        k=(abs(g.t_ns/1e9-t)).idxmin(); px,py=g.x[k],g.y[k]; a=L[(L.t==t)&(L.id==thief)]; b=L[(L.t==t)&(L.id==own)]
        f=lambda q:'absent' if len(q)==0 else f'({q.ox.iloc[0]:.2f},{q.oy.iloc[0]:.2f}) m{int(q.matched.iloc[0])} h{int(q.hits.iloc[0])} c{int(q.confirmed.iloc[0])} v{q.speed.iloc[0]} d{np.hypot(q.ox.iloc[0]-px,q.oy.iloc[0]-py):.2f} {q.cls.iloc[0]}'
        if len(a) or len(b): print(f'{t-s["t0"]:5.2f} | {f(a)} | {f(b)}')
