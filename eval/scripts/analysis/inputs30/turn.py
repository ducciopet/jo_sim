# do the errors grow when the robot turns / moves? rows of the budget against the robot's yaw rate at that instant
import numpy as np,pandas as pd,rosbag2_py as rb; from rclpy.serialization import deserialize_message as de; from nav_msgs.msg import Odometry; from multiprocessing import Pool
S=__import__('os').environ['SINS_SCRATCH']+'/'; D='/home/duccio/datasets_SINS/derived'; pd.set_option('display.width',200)
def od(w):
    b=f'{D}/{"frontcal_root" if w[:2] in ("0_","10") else "scan80_root"}/derived/coda_windows/coda{w}_odom'; R=rb.SequentialReader(); R.open(rb.StorageOptions(uri=b,storage_id=''),rb.ConverterOptions('','')); R.set_filter(rb.StorageFilter(topics=['/odometry/filtered'])); r=[]
    while R.has_next():
        k,x,_=R.read_next(); m=de(x,Odometry); q=m.pose.pose.orientation; p=m.pose.pose.position; r.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,p.x,p.y,np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))))
    r=np.array(r); y=np.unwrap(r[:,3]); w_=np.abs(np.gradient(y,r[:,0])); v=np.hypot(np.gradient(r[:,1],r[:,0]),np.gradient(r[:,2],r[:,0])); k=np.ones(5)/5; return w,r[:,0],np.convolve(np.degrees(w_),k,'same'),np.convolve(v,k,'same')
W='0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1 2_s1 2_s2 2_s3 2_s4 3_s1 3_s2 18_s1 18_s2 18_s3'.split()
if __name__=='__main__':
    with Pool(9) as p: O={r[0]:r[1:] for r in p.map(od,W)}
    P=pd.read_csv(S+'bud/fp2.csv.gz'); F=pd.read_csv(S+'bud/fn2.csv.gz'); B=[-1,2,5,10,20,999]; L=['<2','2-5','5-10','10-20','>20 deg/s']
    for n,Q in (('dev',W[:9]),('unseen',W[9:])):
        T=pd.Series(np.concatenate([O[w][1] for w in Q])); N=pd.cut(T,B,labels=L).value_counts().sort_index()
        f=lambda X:pd.cut(pd.Series([np.interp(r.t,O[r.w][0],O[r.w][1]) for r in X.itertuples()]),B,labels=L).value_counts().sort_index()
        a=P[P.w.isin(Q)&(P.cause=='on nothing annotated')]; d=a[a.state=='dynamic']; m=F[F.w.isin(Q)&(F.cause=='track there, static')&(F.state=='dynamic')]
        print(n); print(pd.DataFrame(dict(scans=N,false_dynamic=f(d),per_scan=(f(d)/N).round(2),false_pd=f(a[a.state!='dynamic']),movers_called_static=f(m),mps=(f(m)/N).round(2))).to_string())
    print('speed, deg/s by window',{w:(round(float(np.median(O[w][2])),1),round(float(np.percentile(O[w][1],90)),0)) for w in W})
