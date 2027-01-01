#!/usr/bin/env python3
"""Confirmed tracks unseen for 1 s or more: does their speed grow with no observation, and how far are they carried. From the tracker log (track_debug_csv). usage (evaluation container): unseen_speed.py <csv> ..."""
import sys,numpy as np,pandas as pd
for p in sys.argv[1:]:
    L=pd.read_csv(p,on_bad_lines='skip',low_memory=False,usecols=['t','id','confirmed','matched','missed','speed','cls','x','y','ox','oy']).sort_values(['id','t'],kind='stable'); L=L[L.confirmed==1]
    L['run']=(L.matched==1).cumsum(); m=L[L.matched==0]; g=m.groupby(['id','run']).agg(n=('t','size'),t0=('t','first'),t1=('t','last'),v0=('speed','first'),v1=('speed','last'),dx=('x','last'),dy=('y','last'),ox=('ox','last'),oy=('oy','last'),cls=('cls','first'))
    g['d']=np.hypot(g.dx-g.ox,g.dy-g.oy); g=g[g.t1-g.t0>=.95]
    print(p.split('/')[-2],'unseen >= 1 s:',len(g),'| speed grew by > 0.1:',round((g.v1-g.v0>.1).mean(),2),'fell:',round((g.v0-g.v1>.1).mean(),2),'| median v first',g.v0.median(),'last',g.v1.median(),'p90 last',round(g.v1.quantile(.9),2),'| carried away m median',round(g.d.median(),2),'p90',round(g.d.quantile(.9),2),'| person tracks',int((g.cls=='person').sum()),'grew',round((g.v1-g.v0>.1)[g.cls=='person'].mean(),2))
