import sys, numpy as np
sys.argv=['x','steady','6']
src=open('eval/scripts/forelab/cam_lidar_align.py').read()
src=src[:src.index("def nn_stats")].replace('Path(__file__).resolve().parents[3]','Path("/home/duccio/Desktop/jo_sim_sins")')
exec(src)
def fit(P, th=0.03, it=600):
    rng=np.random.default_rng(1); best=None
    for _ in range(it):
        s=P[rng.choice(len(P),3,replace=False)]; n=np.cross(s[1]-s[0],s[2]-s[0]); nn=np.linalg.norm(n)
        if nn<1e-9: continue
        n/=nn; n*=np.sign(n[2]) or 1
        if n[2]<0.95: continue
        d=-n@s[0]; k=(np.abs(P@n+d)<th).sum()
        if best is None or k>best[0]: best=(k,n,d)
    _,n,d=best; Q=P[np.abs(P@n+d)<th]; c=Q.mean(0); _,_,Vt=np.linalg.svd(Q-c); n=Vt[-1]; n*=np.sign(n[2]); return n,-n@c,len(Q)
L=np.concatenate(dst_all); L=L[(L[:,2]>-1.35)&(L[:,2]<-1.0)]
D=np.concatenate(src_all)[::4]; D=D[(D[:,2]>-1.6)&(D[:,2]<-0.95)]
for nm,P in (('lidar',L),('depth',D)):
    n,d,k=fit(P); print(f'{nm}: n={np.round(n,4)} height of sensor-frame origin above floor {d:.3f} m, pitch(about y) {np.degrees(np.arctan2(n[0],n[2])):.2f} roll(about x) {np.degrees(np.arctan2(n[1],n[2])):.2f} deg, inliers {k}')
# camera height above floor = floor offset evaluated at the camera origin (velodyne frame)
cam=T_v_d[:3,3]; n,d,k=fit(D); print('camera origin above the depth floor', round(float(n@cam+d),3), 'm')
