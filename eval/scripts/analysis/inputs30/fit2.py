import numpy as np,sys,os,rosbag2_py as r; from scipy.interpolate import CubicSpline; from scipy.spatial.transform import Rotation as Ro; from rclpy.serialization import deserialize_message as de; from nav_msgs.msg import Odometry; from multiprocessing import Pool
S=__import__('os').environ['SINS_SCRATCH']+'/inp/'; D='/home/duccio/datasets_SINS/derived/coda_windows'
def odom(b):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=b,storage_id=''),r.ConverterOptions('','')); R.set_filter(r.StorageFilter(topics=['/odometry/filtered'])); P=[]
    while R.has_next(): m=de(R.read_next()[1],Odometry); q=m.pose.pose.orientation; P.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,Ro.from_quat([q.x,q.y,q.z,q.w]).as_euler('zyx')[0],m.pose.pose.position.x,m.pose.pose.position.y))
    P=np.array(P); P[:,1]=np.unwrap(P[:,1]); return P
def one(w):
    Z=np.load(f'{S}icp_{w}.npz'); I=Z['icp']; o=f'{D}/coda{w.replace("_s","_w").removeprefix("0_") if w[:2]=="0_" else w.replace("_s","_w")}_odom'
    if not os.path.isdir(o): o=f'{D}/coda{w.replace("_s","_w")}_odom'
    P=odom(o); out=[w]; good=(I[:,8]>.3)&(I[:,9]<.06)&(I[:,1]-I[:,0]<.15)
    ts=np.r_[I[0,0],I[:,1]]; Y=np.r_[0,np.cumsum(I[:,4])]; bad=np.r_[0,np.cumsum(~good)]; h=5
    f=CubicSpline(P[:,0],P[:,1]); i=np.arange(0,len(ts)-h); i=i[bad[i+h]==bad[i]]; dy=Y[i+h]-Y[i]; el=ts[i+h]-ts[i]
    T=np.arange(-.05,.2001,.005)       # scans of _s are stamped 80 ms early: tau = pose time - stamp of the _s scan; 0.08 = original stamp
    E=np.array([np.r_[f(ts[i+h]+t)-f(ts[i]+t)-dy] for t in T]); rate=np.gradient(Y,ts); acc=np.abs(rate[i+h]-rate[i])>np.radians(6)   # a delay shows only where the turn rate changes
    if acc.sum()<30: return f"{w:6s} good steps {good.mean():.2f} turn changes {int(acc.sum())}: too few"
    ix=np.where(acc)[0]; g=lambda j:T[np.argmin((np.minimum(np.abs(E[:,j]),np.radians(3))**2).sum(1))]; k=g(ix); bl=(ts[i[ix]]//2).astype(int); u=np.unique(bl); rng=np.random.default_rng(0); B=[g(np.concatenate([ix[bl==c] for c in rng.choice(u,len(u))])) for _ in range(200)]
    rm=lambda t:np.degrees(np.sqrt(np.mean(E[np.argmin(abs(T-t))][ix]**2))); jr=np.degrees(np.std(np.diff(P[:,1],2)))/np.sqrt(6)
    return f'{w:6s} n {len(ix):4d} | pose = stamp now used {1e3*k:+4.0f} ms [{1e3*np.quantile(B,.025):+.0f},{1e3*np.quantile(B,.975):+.0f}] | yaw error over 0.5 s, deg rms: original stamps {rm(.08):.2f}, now {rm(0):.2f}, best delay {rm(k):.2f} | jitter of the poses {jr:.3f} deg'
if __name__=='__main__':
    with Pool(9) as p: print('\n'.join(p.map(one,sys.argv[1:],chunksize=1)))
