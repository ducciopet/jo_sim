"""same coda_v11vl runs: old completion (RI, coda_v10vb) on their raw tracks vs what the node published, e4.
usage (evaluation container, from the repo root): vb11_paired.py <V11 runs dir>"""
import sys,os,glob,json,argparse
from multiprocessing import Pool
D=sys.argv[1]; sys.argv=['x','-','-']; sys.path[:0]=['eval','eval/scripts/analysis']
import coda_eval as C, vehicle_box as VB
from vehicle_box_live2 import raw
from harness.metrics import EvalConfig,evaluate
from harness.ros_io import load_obstacles,load_odometry,load_track_classes
from harness.tracks import make_tracks
def one(d):
    b=os.path.basename(d); w,k=b.rsplit('_r',1); a='V11'; run=f"{d}/{a if k=='1' else a+'r'+k}_v2_coda{w if '_' in w else '0_'+w}"
    c=argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); od=load_odometry(c.odom); gt,ign,fr,_=C.build_gt(c.gt,od,c); z=C.odom_ground_z(c.odom); on=load_obstacles(run)[0]
    off=raw(run); cl=load_track_classes(run); off['class']=[cl.get((int(t),int(i)),'') for t,i in zip(off.t_ns,off.track_id)]
    V={}; [V.setdefault((int(r.t_ns),r.z,r.h),[]).append((r.vx,r.vy,r.score)) for r in on[on.l.notna()].itertuples()]
    import numpy as np; X=np.array([V.get((int(t),p,q),[(0.,0.,0.)])[0] for t,p,q in zip(off.t_ns,off.z,off.h)]); off['vx'],off['vy'],off['score']=X.T
    def e(p):
        q,g,_=C.joint_ignore(p,ign,fr,od,z,c); M=evaluate(gt,q,EvalConfig(match_dist=c.match_dist,label_mode='full',skip_missing_gt=False,frame_times=None,pred_gate_fn=g)).to_dict(); return M['fp']+M['fn']+M['idsw']
    return b,e(make_tracks(VB.complete(off,od,'RI')[0].assign(**{'class':''}).to_dict('records'))),e(on)
with Pool(8) as P: R=P.map(one,sorted(glob.glob(D+'/*_r[123]')),chunksize=1)
for r in R: print(*r,r[2]-r[1])
x=[r[2]-r[1] for r in R]; print('new boxes better',sum(v<0 for v in x),'worse',sum(v>0 for v in x),'equal',sum(v==0 for v in x),'sum/rep',sum(x)/3, 'MOTA RI',100*(1-sum(r[1] for r in R)/37593),'ON',100*(1-sum(r[2] for r in R)/37593))
