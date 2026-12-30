# corrected poses at the scan stamps of the _s windows. D: original poses at stamp + 80 ms - (delay measured); I: the same, with the yaw steps of scan-to-scan ICP (slow part from the poses). No ground truth, no score used
import sys; sys.argv=['x']; S=__import__('os').environ['SINS_SCRATCH']+'/'
import numpy as np,rosbag2_py as r; from scipy.spatial.transform import Rotation as Ro,Slerp; from scipy.ndimage import gaussian_filter1d as gf; from rclpy.serialization import deserialize_message as de; from nav_msgs.msg import Odometry; from multiprocessing import Pool
B='/home/duccio/datasets_SINS/derived/'
# ms the pose must be later than the stamp now used: mean of the two estimators (scan_skew, fit2), 0 where neither has enough turning
DL={'0_s1':0,'0_s2':14,'0_s3':9,'10_s1':25,'10_s2':18,'10_s3':0,'10_s4':20,'10_s5':0,'16_s1':10,'2_s1':0,'2_s2':28,'2_s3':53,'2_s4':28,'3_s1':16,'3_s2':39,'18_s1':6,'18_s2':0,'18_s3':35}
def odom(b):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=b,storage_id=''),r.ConverterOptions('','')); R.set_filter(r.StorageFilter(topics=['/odometry/filtered'])); P=[]
    while R.has_next(): m=de(R.read_next()[1],Odometry); p=m.pose.pose; P.append((m.header.stamp.sec*10**9+m.header.stamp.nanosec,p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w))
    return np.array([x[0] for x in P],np.int64),np.array([x[1:] for x in P])
def one(w):
    ts,cur=odom(f'{B}scan80_root/derived/coda_windows/coda{w}_odom'); t0,o=odom(f'{B}coda_windows/coda{w.replace("_s","_w")}_odom'); b=t0[0]; to=(t0-b)/1e9; T=(ts-b)/1e9
    sl=Slerp(to,Ro.from_quat(o[:,3:])); at=lambda x:np.c_[np.stack([np.interp(x,to,o[:,i]) for i in range(3)],1),sl(np.clip(x,to[0],to[-1])).as_quat()]
    D=at(T+DL[w]/1e3); I=np.load(f'{S}inp/icp_{w}.npz')['icp']; it=np.round((I[:,1]*1e9-b)/1e9,4); y=np.unwrap(Ro.from_quat(D[:,3:]).as_euler('zyx')[:,0]); st=np.diff(y).copy(); good=0
    for k in range(1,len(T)):
        j=np.argmin(abs(I[:,1]-ts[k]/1e9))
        if abs(I[j,1]-ts[k]/1e9)<.005 and I[j,8]>.3 and I[j,9]<.06 and I[j,1]-I[j,0]<.15 and abs(I[j,4]-st[k-1])<np.radians(4): st[k-1]=I[j,4]; good+=1
    Y=np.r_[y[0],y[0]+np.cumsum(st)]; Y=Y+gf(y-Y,10,mode='nearest'); N=D.copy(); N[:,3:]=(Ro.from_rotvec(np.c_[0*y,0*y,Y-y])*Ro.from_quat(D[:,3:])).as_quat()
    np.savez(f'{S}pose/{w}.npz',t=ts,A=cur,D=D,I=N); yc=np.unwrap(Ro.from_quat(cur[:,3:]).as_euler('zyx')[:,0]); f=lambda a:np.degrees(np.sqrt(np.mean((a-yc)**2))); return f'{w} ICP used {good/len(st):.2f} | yaw changed, deg rms: D {f(y):.2f} I {f(Y):.2f} max {np.degrees(np.abs(Y-yc).max()):.1f}'
if __name__=='__main__':
    with Pool(9) as p: print('\n'.join(p.map(one,DL)))
