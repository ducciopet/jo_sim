# e4 of the pose arms: boxes brought back to the poses of the ground truth in use, so all arms are scored against the same annotations
import os,sys,json,argparse; J='/home/duccio/Desktop/jo_sim_sins'; os.chdir(J); sys.path[:0]=[J+'/eval']; ARMS=sys.argv[1].split(','); sys.argv=['x']; P=__import__('os').environ['SINS_SCRATCH']+'/pose/'
import numpy as np,pandas as pd,coda_eval as C; from multiprocessing import Pool; from scipy.spatial.transform import Rotation as Ro; from harness.metrics import EvalConfig,evaluate; from harness.ros_io import load_obstacles,load_odometry
D='/home/duccio/datasets_SINS/derived'; DEV='0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1'.split(); UN='2_s1 2_s2 2_s3 2_s4 3_s1 3_s2 18_s1 18_s2 18_s3'.split()
def one(w):
    c=argparse.Namespace(**json.load(open(f"eval/results/dev/smallbox36_aw/e4_SB_{w.replace('_s','_w')}.json"))['config']); c.gt=f'{D}/frontcal_root/derived/coda_windows_fov/coda{w}_gt.csv' if w[:2] in('0_','10') else c.gt; od=load_odometry(c.odom); gt,ign,fr,_=C.build_gt(c.gt,od,c); z=C.odom_ground_z(c.odom); Z=np.load(f'{P}{w}.npz'); R={}
    for a in ARMS:
        o=load_obstacles(f'{P}{w}/{a}/bag',topic=None)[0].copy()
        if a!='A' and a in Z:
            m=o.x.notna().to_numpy(); t=o.t_ns.to_numpy()[m]; k=np.clip(np.searchsorted(Z['t'],t),1,len(Z['t'])-1); k=np.where(abs(Z['t'][k-1]-t)<abs(Z['t'][k]-t),k-1,k); rn,ro=Ro.from_quat(Z[a][k,3:]),Ro.from_quat(Z['A'][k,3:]); E=ro*rn.inv(); q=E.apply(o.loc[m,['x','y','z']].to_numpy(float)-Z[a][k,:3])+Z['A'][k,:3]; o.loc[m,['x','y','z']]=q; o.loc[m,'yaw']=o.loc[m,'yaw'].to_numpy(float)+E.as_euler('zyx')[:,0]
        p,gate,_=C.joint_ignore(o,ign,fr,od,z,c)
        for l in('full','dynamic_only'): s=evaluate(gt,p,EvalConfig(match_dist=c.match_dist,label_mode=l,skip_missing_gt=False,frame_times=None,pred_gate_fn=gate)).to_dict(); R[a,l]=np.array([s['fp'],s['fn'],s['idsw'],s['num_gt']])
    return w,R
if __name__=='__main__':
    with Pool(9) as p: R=dict(p.map(one,DEV+UN,chunksize=1))
    for n,W in(('dev',DEV),('unseen',UN)):
        for l in('full','dynamic_only'):
            for a in ARMS: q=sum(R[w][a,l] for w in W); print(f'{n:7s}{l:13s}{a:3s} errors {q[:3].sum()} MOTA {100-100*q[:3].sum()/q[3]:.2f} fp fn idsw {q[:3].tolist()}',{w:int((R[w][a,l]-R[w][ARMS[0],l])[:3].sum()) for w in W} if a!=ARMS[0] else '')
