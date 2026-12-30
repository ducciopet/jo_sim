# where the false / missed rows of a replay arm appear against off, by published box place
import os,sys,json,argparse; J=str(__import__('pathlib').Path(__file__).resolve().parents[4]); os.chdir(J); sys.path[:0]=[J+'/eval']; W=sys.argv[1:]; sys.argv=['x']
import numpy as np,pandas as pd,coda_eval as C; from harness.metrics import EvalConfig,make_grid,sample_gt,sample_pred,_match; from harness.ros_io import load_obstacles,load_odometry
S=os.environ['STAY']
for w in W:
    c=argparse.Namespace(**json.load(open(f"eval/results/dev/smallbox36_aw/e4_SB_{w.replace('_s','_w')}.json"))['config']); od=load_odometry(c.odom); gt,ign,fr,_=C.build_gt(c.gt,od,c); z=C.odom_ground_z(c.odom); F={}
    for a in ('off','on'):
        o=load_obstacles(f'{S}{w}/bag',topic=f'/{a}/obstacles')[0]; p,gate,_=C.joint_ignore(o,ign,fr,od,z,c); cfg=EvalConfig(match_dist=c.match_dist,label_mode='full',skip_missing_gt=False,frame_times=None,pred_gate_fn=gate); grid=make_grid(gt,cfg); r=[]
        for t,g,P in zip(grid,sample_gt(gt,grid,cfg),sample_pred(p,grid,cfg)):
            P=gate(t,g,P); m={j for _,j,_ in _match(g,P,c.match_dist)[0]}
            r+=[(t,int(q[0]),q[1],q[2],q[3]) for j,q in enumerate(P) if j not in m]
        F[a]=pd.DataFrame(r,columns='t id x y state'.split())
    print(w,'false rows',{a:len(f) for a,f in F.items()})
    for a in F: q=F[a].copy(); q['cx'],q['cy']=(q.x/4).round()*4,(q.y/4).round()*4; F[a]=q.groupby(['cx','cy','state']).agg(n=('t','size'),ids=('id','nunique'))
    d=F['on'].join(F['off'],how='outer',rsuffix='_off').fillna(0); d['diff']=d.n-d.n_off; print(d.reindex(d['diff'].abs().sort_values(ascending=False).index).head(8).astype(int).to_string())
    print('sum of positive',int(d['diff'].clip(lower=0).sum()),'negative',int(d['diff'].clip(upper=0).sum()))
