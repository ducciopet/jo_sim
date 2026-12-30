# e4 errors of the boxes given by tracks that hopped. Boxes = tracks topic, states dynamic / potentially_dynamic
import sys,os,json,argparse; J=str(__import__('pathlib').Path(__file__).resolve().parents[4]); os.chdir(J); sys.path[:0]=[J+'/eval',__import__('os').environ['FRAG']]; W=sys.argv[1:]; sys.argv=['x']; H=__import__('os').environ['HOP']
import mech,numpy as np,pandas as pd,coda_eval as C,rosbag2_py as rb; from multiprocessing import Pool; from harness.metrics import EvalConfig,make_grid,sample_gt,sample_pred,_match; from harness.ros_io import load_odometry; from harness.tracks import make_tracks,EMPTY_FRAME_ID; from rclpy.serialization import deserialize_message as de; from vision_msgs.msg import Detection3DArray
X=pd.read_csv(H+'hops.csv.gz')
def one(w):
    c=argparse.Namespace(**json.load(open(f"eval/results/dev/smallbox36_aw/e4_SB_{w.replace('_s','_w')}.json"))['config']); D=__import__('os').environ['SINS_DERIVED']
    if w[:2] in ('0_','10'): c.gt=f'{D}/frontcal_root/derived/coda_windows_fov/coda{w}_gt.csv'
    od=load_odometry(c.odom); gt,ign,fr,_=C.build_gt(c.gt,od,c); T=mech.rd(f'{mech.F}/dbg_{w}/bag',['/sins/tracker/tracks'])['/sins/tracker/tracks']; r=[]; z=C.odom_ground_z(c.odom)
    for t,L in T.items():
        p=[o for o in L if o[6] in ('dynamic','potentially_dynamic')]
        if not p: r.append(dict(t_ns=t,track_id=EMPTY_FRAME_ID))
        for o in p: r.append(dict(t_ns=t,track_id=int(o[5].split('_')[-1]),x=o[0],y=o[1],z=float(np.interp(t/1e9,z[:,0],z[:,1]))+1,l=o[2],w=o[3],h=o[4],yaw=0.,state=o[6],score=1.))
    q,gate,_=C.joint_ignore(make_tracks(r),ign,fr,od,z,c); cfg=EvalConfig(match_dist=c.match_dist,label_mode='full',skip_missing_gt=False,frame_times=None,pred_gate_fn=gate); grid=make_grid(gt,cfg); h=X[(X.w==w)&(X.agent!='same')]; f2=h[h.hits==2].groupby('id').t.min().to_dict(); fl=h[h.hits>2].groupby('id').t.agg(list).to_dict(); o=[]; fn=0
    for t,g,P in zip(grid,sample_gt(gt,grid,cfg),sample_pred(q,grid,cfg)):
        P=gate(t,g,P); m={j for _,j,_ in _match(g,P,c.match_dist)[0]}; fn+=len(g)-len(m)
        for j,p in enumerate(P):
            i=int(p[0]); l=[u for u in fl.get(i,[]) if u<=t]; k=('2nd obs' if i in f2 else '')+('+' if i in f2 and l else '')+('later' if l else ''); o.append((w,i,j in m,k or 'no hop',p[3],t,max(l) if l else -1,min(l) if l else -1))
    return o,fn
if __name__=='__main__':
    with Pool(9) as p: Q=p.map(one,W,chunksize=1)
    R=pd.DataFrame(sum((q[0] for q in Q),[]),columns='w id ok hop state t last first'.split()); R.to_csv(H+'rows.csv.gz',index=False)
