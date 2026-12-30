import os,sys,json,argparse,glob; J='/home/duccio/Desktop/jo_sim_sins'; os.chdir(J); sys.path[:0]=[J+'/eval']; sys.argv=['x']
import numpy as np,coda_eval as C,harness.metrics as M; from multiprocessing import Pool; from harness.ros_io import load_obstacles,load_odometry
D='/home/duccio/datasets_SINS/derived'; F=D+'/sins_final/dev/free15_aw/coda'; ARMS=sorted(os.listdir(F)); old=M.make_grid; js=glob.glob('eval/results/dev/free15_aw/*e4*.json')+glob.glob('eval/results/dev/free15_aw/**/*.json',recursive=True)
base=vars(argparse.Namespace(**json.load(open('eval/results/dev/smallbox36_aw/e4_SB_3_w2.json'))['config']))
W2=lambda w: '0_'+w if w[0]=='w' else w
def one(a):
    w,arm,k=a; b=[x for x in glob.glob(f'{F}/{arm}/{w}_r{k}/*_v2_coda*') if not x.endswith('_logs') and not x.endswith('.done')]
    if not b: return a,None
    c=argparse.Namespace(**base); c.gt=f'{D}/coda_windows/coda{W2(w)}_gt.csv'; c.odom=f'{D}/coda_windows/coda{W2(w)}_odom'; od=load_odometry(c.odom); gt,ign,fr,_=C.build_gt(c.gt,od,c); z=C.odom_ground_z(c.odom); o=load_obstacles(b[0],topic=None)[0]; p,gate,_=C.joint_ignore(o,ign,fr,od,z,c); r={}
    for m in('used','own'):
        M.make_grid=old if m=='used' else (lambda g,cfg: np.unique(g.t_ns.to_numpy())/1e9+5e-7)
        s=M.evaluate(gt,p,M.EvalConfig(match_dist=1.0,label_mode='full',skip_missing_gt=False,frame_times=None if m=='used' else fr/1e9,pred_gate_fn=gate)).to_dict(); r[m]=[s['fp'],s['fn'],s['idsw'],s['num_gt']]
    return a,r
W=sorted({x.rsplit('_r',1)[0] for x in os.listdir(f'{F}/{ARMS[0]}') if '_r' in x})
with Pool(10) as p: R=dict(p.map(one,[(w,a,k) for w in W for a in ARMS for k in(1,2,3)],chunksize=1))
for n,V in(('dev',[w for w in W if w[:2] not in('2_','3_','18')]),('unseen',[w for w in W if w[:2] in('2_','3_','18')])):
    for m in('used','own'):
        T={a:sum(np.array(R[w,a,k][m]) for w in V for k in(1,2,3)) for a in ARMS}; d=[sum(R[w,ARMS[1],k][m][:3])-sum(R[w,ARMS[0],k][m][:3]) for w in V for k in(1,2,3)]
        print(n,m,{a:(int(t[:3].sum()),round(100-100*t[:3].sum()/t[3],2),t.tolist()) for a,t in T.items()},f'| {ARMS[1]}-{ARMS[0]} better {sum(x<0 for x in d)} worse {sum(x>0 for x in d)} of {len(d)}')
    print({w:[sum(R[w,ARMS[1],k]['own'][:3])-sum(R[w,ARMS[0],k]['own'][:3]) for k in(1,2,3)] for w in V})
