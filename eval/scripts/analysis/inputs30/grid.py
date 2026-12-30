# e4 with the fixed 10 Hz grid (in use) and with the annotated scans themselves as the grid
import os,sys,json,argparse; J='/home/duccio/Desktop/jo_sim_sins'; os.chdir(J); sys.path[:0]=[J+'/eval']; sys.argv=['x']
import numpy as np,pandas as pd,coda_eval as C,harness.metrics as M; from multiprocessing import Pool; from harness.ros_io import load_obstacles,load_odometry
D='/home/duccio/datasets_SINS/derived'; DEV='0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1'.split(); UN='2_s1 2_s2 2_s3 2_s4 3_s1 3_s2 18_s1 18_s2 18_s3'.split(); old=M.make_grid
def one(a):
    w,mode=a; c=argparse.Namespace(**json.load(open(f"eval/results/dev/smallbox36_aw/e4_SB_{w.replace('_s','_w')}.json"))['config']); c.gt=f'{D}/frontcal_root/derived/coda_windows_fov/coda{w}_gt.csv' if w[:2] in ('0_','10') else c.gt
    od=load_odometry(c.odom); gt,ign,fr,_=C.build_gt(c.gt,od,c); z=C.odom_ground_z(c.odom); o=load_obstacles(f'{D}/sins_final/dev/coastmotion36_aw/coda/CB/{w}_r1/CB_v2_coda{w}',topic=None)[0]
    p,gate,_=C.joint_ignore(o,ign,fr,od,z,c); M.make_grid=old if mode=='grid' else (lambda g,cfg: np.unique(g.t_ns.to_numpy())/1e9+5e-7); r=[]
    for l in ('full','dynamic_only'): s=M.evaluate(gt,p,M.EvalConfig(match_dist=c.match_dist,label_mode=l,skip_missing_gt=False,frame_times=None,pred_gate_fn=gate)).to_dict(); r.append([s['fp'],s['fn'],s['idsw'],s['num_gt']])
    return a,np.array(r)
with Pool(9) as p: R=dict(p.map(one,[(w,m) for w in DEV+UN for m in('grid','scans')],chunksize=1))
for n,W in(('dev',DEV),('unseen',UN)):
    for m in('grid','scans'):
        q=sum(R[w,m] for w in W); print(n,m,*[f'| {l} errors {x[:3].sum()} MOTA {100-100*x[:3].sum()/x[3]:.2f} {x.tolist()}' for l,x in zip(('all','dynamic'),q)])
for w in DEV+UN: print(w,R[w,'grid'][0].tolist(),R[w,'scans'][0].tolist())
