#!/usr/bin/env python3
"""ForeLab moving: what SINS publishes when a person stops (24 stops >= 2 s). Text received from the LOQ paper session on 31/12 (baseline paths removed there); NOT run here yet: the paths are the LOQ's.
GT = prepared_calib/forelab_moving_gt.csv (sha256 af309999...), not prepared/. Check values, paper-v2, 3 reps: 24 stops; PD 63 D 6 missed 31 (1019 of 3261 person-instants); PD within 1 s 65%, 2 s 87%; same id 84%. The definition was chosen after the results existed."""
import sys,argparse,json,collections,numpy as np,pandas as pd
from scipy.optimize import linear_sum_assignment
sys.path.insert(0,'/home/duccio/Desktop/jo_sim_sins/eval'); sys.dont_write_bytecode=True
import coda_eval as ce
from harness.ros_io import load_obstacles,load_odometry
from harness.tracks import objects
B='/home/duccio/Desktop/jo_sim_sins/bags/forelab_loq/'; G=B+'prepared_calib/forelab_moving_gt.csv'
cfg=json.load(open('/home/duccio/Desktop/jo_sim_sins/eval/results/forelab/coda_eval_calib/state/S2_moving.json'))['config']; print({k:cfg.get(k) for k in('min_pts','min_range','max_height','match_dist','dyn_speed')})
odom=load_odometry(B+'prepared_calib/odom_forelab_moving')
ns=argparse.Namespace(camera_only=False,dyn_speed=0.3,ignore_undefined=False,min_pts=cfg['min_pts'],min_range=cfg['min_range'],pd_everywhere=True,pd_prev_observable=False,range=20.0,state_buffer=0.0)
gt,ign,frames,_=ce.build_gt(G,odom,ns); gt=objects(gt)
raw=pd.read_csv(G,keep_default_na=False); fov={(int(t),int(i)):str(f)=='True' for t,i,f in zip(raw.t_ns,raw.track_id,raw.in_fov)}
frames=np.sort(np.unique(gt.t_ns)); gb={t:g for t,g in gt.groupby('t_ns')}
seq={i:g.sort_values('t_ns')[['t_ns','state']].to_numpy() for i,g in gt.groupby('track_id')}
print('gt rows',len(gt),'still',(gt.state!='dynamic').sum())
S=[]
for i,s in seq.items():
    t=s[:,0].astype(float)/1e9; d=s[:,1]=='dynamic'; k=0
    while k<len(t):
        if d[k]: k+=1; continue
        j=k
        while j+1<len(t) and not d[j+1] and t[j+1]-t[j]<.35: j+=1
        pre=(t<t[k])&(t>=t[k]-1.05)
        if t[j]-t[k]>=2 and pre.sum()>=8 and d[pre].all():
            inf=[fov.get((int(x),int(i)),False) for x in s[k:j+1,0]]
            S.append(dict(i=int(i),t0=t[k],t1=t[j],ns=s[k:j+1,0].astype('int64'),pre=s[pre,0].astype('int64'),view=np.mean(inf)))
        k=j+1
def load(m,p):
    if m=='sins': r=load_obstacles(p)[0]
    else: r=ce.convert_states(ce.load_csv_tracks(p),'debounced')
    r=objects(r); return r[r.state.isin(['dynamic','potentially_dynamic'])]
R={'SINS':[('sins',B+f'runs/S2{k}_forelab_moving') for k in('','r2','r3')]}
def run(m,p):
    P=load(m,p); by={t:g for t,g in P.groupby('t_ns')}; pt=np.array(sorted(by)); M={}
    for t in frames:
        g=gb[t]; k=np.searchsorted(pt,t,'right')-1; M[t]={}
        if k<0 or t-pt[k]>.25e9: continue
        p=by[pt[k]]; D=np.hypot(g.x.to_numpy()[:,None]-p.x.to_numpy()[None],g.y.to_numpy()[:,None]-p.y.to_numpy()[None])
        for a,b in zip(*linear_sum_assignment(np.where(D<=1,D,1e6))):
            if D[a,b]<=1: M[t][int(g.track_id.iloc[a])]=(int(p.track_id.iloc[b]),p.state.iloc[b])
    out=[]
    for s in S:
        pre=[M[t][s['i']] for t in s['pre'] if s['i'] in M[t]]
        x=[M[t].get(s['i']) for t in s['ns']]; tt=(s['ns']/1e9-s['t0'])
        late=[y for y,u in zip(x,tt) if u>=1]
        ids=[y[0] for y in x if y]
        fp=next((u for y,u in zip(x,tt) if y and y[1]!='dynamic'),np.inf)
        out.append(dict(had=bool(pre),wasD=any(y[1]=='dynamic' for y in pre),pd1=fp<=1,pd2=fp<=2,lat=fp,pd=np.mean([bool(y) and y[1]!='dynamic' for y in late]),dy=np.mean([bool(y) and y[1]=='dynamic' for y in late]),miss=np.mean([y is None for y in late]),same=bool(pre and ids and ids[-1]==pre[-1][0]),view=s['view'],n=len(late)))
    return pd.DataFrame(out)
def show(name,d):
    h=d[d.wasD]; w=lambda c,q:100*np.average(q[c],weights=q.n) if len(q) else float('nan')
    print(f"  {name:12s} n {len(d):3d} was D {len(h):3d} | PD within 1 s {100*h.pd1.mean():3.0f}% 2 s {100*h.pd2.mean():3.0f}% | same id at the end {100*h.same.mean():3.0f}% | from 1 s after the stop, all stops: PD {w('pd',d):3.0f}% D {w('dy',d):3.0f}% missed {w('miss',d):3.0f}%")
al={m:pd.concat([run(*r).assign(rep=k) for k,r in enumerate(v)]) for m,v in R.items()}
for lab,f in (('ALL',lambda d:d),('IN VIEW >=half',lambda d:d[d['view']>=.5]),('NEVER IN VIEW',lambda d:d[d['view']==0])):
    print(lab); [show(m,f(d)) for m,d in al.items()]
