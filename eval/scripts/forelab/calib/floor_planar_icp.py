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
from scipy.spatial import cKDTree
L0=np.concatenate(dst_all); D0=np.concatenate(src_all)
nl,dl,_=fit(L0[(L0[:,2]>-1.35)&(L0[:,2]<-1.0)]); Dd=D0[::4]; nd,dd,_=fit(Dd[(Dd[:,2]>-1.6)&(Dd[:,2]<-0.95)])
# rotation taking the depth floor normal onto the lidar floor normal (about the camera origin), then vertical shift
v=np.cross(nd,nl); s=np.linalg.norm(v); c=nd@nl; Vx=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])
Rf=np.eye(3)+Vx+Vx@Vx*((1-c)/s**2)
co=T_v_d[:3,3]
def apply(Rm,t,P): return (Rm@(P-co).T).T+co+t
D1=apply(Rf,np.zeros(3),D0)
n1,d1,_=fit(D1[::4][(D1[::4,2]>-1.6)&(D1[::4,2]<-0.95)]); dz=d1-dl   # lidar floor: n.p + dl = 0
D1[:,2]-= (d1-dl)
print('floor step: rot deg', np.round(R.from_matrix(Rf).as_euler('xyz',degrees=True),2),'dz', round(-(d1-dl),3))
# planar ICP (x, y, yaw) on structure 0.3 m above the floor up to 2 m, per pair
H=lambda P: P[(P[:,2]>-dl*1.0+0.3-1e-9-0.0+(-0.0))&(P[:,2]<0.9)] if False else P
srcs=[]; k=0
for s_ in src_all:
    n_=len(s_); srcs.append(D1[k:k+n_]); k+=n_
yaw,tx,ty=0.,0.,0.
for it in range(40):
    A_=[];B_=[]
    for s_,dst in zip(srcs,dst_all):
        cz=lambda P:(P[:,2]>-dl+0.3)&(P[:,2]<-dl+2.0)
        S=s_[cz(s_)][::3]; Dt=dst[cz(dst)]
        Rz=R.from_euler('z',yaw).as_matrix(); q=(Rz@(S-co).T).T+co+[tx,ty,0]
        d_,j=cKDTree(Dt[:,:2]).query(q[:,:2]); keep=d_<max(0.05,np.percentile(d_,50))
        A_.append(q[keep,:2]); B_.append(Dt[j[keep],:2])
    P=np.concatenate(A_); Q=np.concatenate(B_); mp,mq=P.mean(0),Q.mean(0)
    U,_,Vt=np.linalg.svd((P-mp).T@(Q-mq)); R2=Vt.T@U.T
    dyaw=np.arctan2(R2[1,0],R2[0,0]); t2=mq-R2@mp
    # compose about co
    yaw+=dyaw; c2=co[:2]; newc=R2@(c2+[tx,ty])+t2; tx,ty=newc-c2
print('planar step: yaw deg', round(np.degrees(yaw),2), 'tx ty', round(tx,3), round(ty,3), 'median NN 2D', round(float(np.median(cKDTree(Q).query(P)[0])),3))
def stats(srcl):
    ds=[cKDTree(dst).query(s_[::3])[0] for s_,dst in zip(srcl,dst_all)]; d=np.concatenate(ds); return round(float(np.median(d)),4), round(float(np.percentile(d,25)),4)
Rz=R.from_euler('z',yaw).as_matrix()
fin=[(Rz@(s_-co).T).T+co+[tx,ty,0] for s_ in srcs]
print('3D NN median/p25 tf_static', stats(src_all), 'after floor', stats(srcs), 'after floor+planar', stats(fin))
Rtot=Rz@Rf; ttot=np.array([tx,ty,-(d1-dl)])
Tcorr=np.eye(4); Tcorr[:3,:3]=Rtot; Tcorr[:3,3]=co+ttot-Rtot@co
Tnew=Tcorr@T_v_d
print('correction in velodyne frame: rpy deg', np.round(R.from_matrix(Rtot).as_euler('xyz',degrees=True),2), 'camera origin shift', np.round(Tnew[:3,3]-co,3))
np.set_printoptions(precision=4,suppress=True); print('T_velodyne_depthoptical corrected\n',Tnew)
np.save('/home/duccio/Desktop/jo_sim_sins/bags/forelab_loq/T_velodyne_depthopt_corrected_steady.npy',Tnew)
