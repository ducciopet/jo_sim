import sys,os,json,argparse; J=str(__import__('pathlib').Path(__file__).resolve().parents[4]); os.chdir(J); sys.path[:0]=[J+'/eval']; WS=sys.argv[1:]; sys.argv=['x']; F=__import__('os').environ['FRAG']
import numpy as np,pandas as pd,coda_eval as C; from multiprocessing import Pool; from harness.metrics import EvalConfig,evaluate,make_grid,sample_gt,sample_pred,_match; from harness.ros_io import load_obstacles,load_odometry
ARM=['recSB','none','cut','near','far','all','recSC']
def one(w):
    c=argparse.Namespace(**json.load(open(f'eval/results/dev/smallbox36_aw/e4_SB_{w}.json'))['config']); it=w.replace('_w','_s'); od=load_odometry(c.odom); gt,ign,fr,_=C.build_gt(c.gt,od,c); z=C.odom_ground_z(c.odom); raw=pd.read_csv(c.gt,keep_default_na=False); cls=dict(zip(raw.track_id,raw['class'])); R={}; S={}
    for a in ARM:
        pr=load_obstacles(c.run if a=='recSB' else c.run.replace('SB','SC') if a=='recSC' else f'{F}/{it}/bag',topic=None if a[:3]=='rec' else f'/{a}/obstacles')[0]
        p,gate,_=C.joint_ignore(pr,ign,fr,od,z,c); cfg=EvalConfig(match_dist=c.match_dist,label_mode='full',skip_missing_gt=False,frame_times=None,pred_gate_fn=gate); s=evaluate(gt,p,cfg).to_dict(); pm=0; grid=make_grid(gt,cfg)
        for t,G,P in zip(grid,sample_gt(gt,grid,cfg),sample_pred(p,grid,cfg)):
            P=gate(t,G,P); mg={m[0]:P[m[1]][0] for m in _match(G,P,c.match_dist)[0]}
            for i,g in enumerate(G):
                h=cls.get(g[0])=='Pedestrian'; pm+=h and i not in mg
                if h: S.setdefault((round(t,2),g[0]),{})[a]=(mg.get(i),g[1],g[2])
        R[a]=(s['fp'],s['fn'],s['idsw'],pm)
    return w,R,[dict(w=w,t=k[0],id=k[1],x=next(iter(v.values()))[1],y=next(iter(v.values()))[2],**{a:v.get(a,(None,))[0] for a in ARM}) for k,v in S.items()]
if __name__=='__main__':
    with Pool(9) as p: Q=p.map(one,WS,chunksize=1)
    print('arm    errors  fp   fn  idsw  people missed | errors by window')
    for a in ARM: q=[x[1][a] for x in Q]; s=np.sum(q,0); print(f'{a:6s} {s[:3].sum():5d} {s[0]:5d} {s[1]:5d} {s[2]:4d} {s[3]:5d} |',{x[0]:int(sum(x[1][a][:3])) for x in Q})
    pd.DataFrame(sum((x[2] for x in Q),[])).to_csv(F+'/people.csv.gz',index=False)
