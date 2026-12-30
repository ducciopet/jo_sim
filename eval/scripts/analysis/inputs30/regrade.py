import os,sys,json,argparse,glob; J='/home/duccio/Desktop/jo_sim_sins'; os.chdir(J); sys.path[:0]=[J+'/eval']; sys.argv=['x']
import numpy as np,pandas as pd,coda_eval as C,harness.metrics as M; from multiprocessing import Pool; from scipy.spatial.transform import Rotation as Ro; from harness.ros_io import load_obstacles,load_odometry
D='/home/duccio/datasets_SINS/derived'; R0=D+'/sins_final/dev/'; S=__import__('os').environ['SINS_SCRATCH']+'/'; P=S+'pose/'; DEV='0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1'.split(); UN='2_s1 2_s2 2_s3 2_s4 3_s1 3_s2 18_s1 18_s2 18_s3'.split(); old=M.make_grid
runs={}
for ex in('coastmotion36_aw','smallbox36_aw'):
    for a in sorted(os.listdir(R0+ex+'/coda')): runs[f'{ex[:5]}:{a}']=lambda w,ex=ex,a=a: glob.glob(f'{R0}{ex}/coda/{a}/{w}_r1/*_v2_coda{w}')
for a in 'ADI': runs['pose:'+a]=lambda w,a=a: glob.glob(f'{P}{w}/{a}/bag')
for a in sorted({os.path.basename(x) for x in glob.glob(S+'stay/3_s2/*') if os.path.isdir(x+'/bag')}): runs['stay:'+a]=lambda w,a=a: glob.glob(f'{S}stay/{w}/{a}/bag')
def one(w):
    c=argparse.Namespace(**json.load(open(f"eval/results/dev/smallbox36_aw/e4_SB_{w.replace('_s','_w')}.json"))['config']); c.gt=f'{D}/frontcal_root/derived/coda_windows_fov/coda{w}_gt.csv' if w[:2] in ('0_','10') else c.gt
    od=load_odometry(c.odom); gt,ign,fr,_=C.build_gt(c.gt,od,c); z=C.odom_ground_z(c.odom); Z=np.load(f'{P}{w}.npz'); out={}
    for k,f in runs.items():
        b=f(w)
        if not b: continue
        o=load_obstacles(b[0],topic=None)[0].copy(); a=k[-1]
        if k in('pose:D','pose:I'):
            m=o.x.notna().to_numpy(); t=o.t_ns.to_numpy()[m]; q=np.array([np.argmin(abs(Z['t']-x)) for x in t]); rn,ro=Ro.from_quat(Z[a][q,3:]),Ro.from_quat(Z['A'][q,3:]); E=ro*rn.inv(); o.loc[m,['x','y','z']]=E.apply(o.loc[m,['x','y','z']].to_numpy(float)-Z[a][q,:3])+Z['A'][q,:3]
        p,gate,_=C.joint_ignore(o,ign,fr,od,z,c)
        for mode in('used','no holes','own scan'):
            M.make_grid=old if mode!='own scan' else (lambda g,cfg: np.unique(g.t_ns.to_numpy())/1e9+5e-7)
            for l in('full','dynamic_only'): s=M.evaluate(gt,p,M.EvalConfig(match_dist=c.match_dist,label_mode=l,skip_missing_gt=False,frame_times=None if mode=='used' else fr/1e9,pred_gate_fn=gate)).to_dict(); out[k,mode,l]=np.array([s['fp'],s['fn'],s['idsw'],s['num_gt']])
    return w,out
with Pool(9) as p: R=dict(p.map(one,DEV+UN,chunksize=1))
for n,W in(('dev',DEV),('unseen',UN)):
    for k in runs:
        if not all((k,'used','full') in R[w] for w in W): print(n,k,'missing',sum((k,'used','full') in R[w] for w in W)); continue
        s=f'{n:7s}{k:12s}'
        for mode in('used','no holes','own scan'):
            for l in('full','dynamic_only'): q=sum(R[w][k,mode,l] for w in W); s+=f' | {mode} {l[:4]} {q[:3].sum()} {100-100*q[:3].sum()/q[3]:.2f}'
        print(s)
