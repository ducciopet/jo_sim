#!/usr/bin/env python3
"""The front camera fitted on sequences 0 and 10 (front_calib.yaml), read on the windows of sequences 11 and 12, never used for the fit; then a fit of their own, to compare (30/12). Needs the odometry and the static transforms of any SINS run of each window, as <runs dir>/<window>_r1/CR_v2_coda<window>.
usage (evaluation container): front_calib_unseen.py <windows dir> <runs dir> /dev/null 11_w1 12_w1"""
import sys,yaml,numpy as np
from pathlib import Path; H=Path(__file__).resolve(); sys.path.insert(0,str(H.parent))
import front_calib_joint as J
from multiprocessing import Pool
from scipy.spatial.transform import Rotation as Ro
W=['11_w1','11_w2','11_w3','12_w1','12_w2','12_w3']
Y=yaml.safe_load(open(H.parents[3]/'eval/results/dev/front_calib_29dec/front_calib.yaml'))
T=np.array(Y['velodyne_T_camera']).reshape(4,4); K=Y['K']; c=np.r_[K,Ro.from_matrix(T[:3,:3]).as_rotvec(),T[:3,3]]
if __name__=='__main__':
    with Pool(6) as p: Z=dict(zip(W,p.map(J.data,W,chunksize=1)))
    for w in W:
        d=Z[w]; f=J.vec(d['K'],d['Tc']); print(w,'file K',np.round(f[:4],1),'pos on lidar',np.round(f[7:],3),'matches',len(d['X']))
    with Pool(6) as p: r=p.map(J.check,[(c,Z[w]) for w in W])
    for w,k in zip(W,r): print(f'{w} KEPT-OUT camera of 0/10: offset {1e3*k[0]:.0f} ms, error {k[1]:.1f} px ({k[2]:.0%} within 5); file {k[3]:.1f} px',flush=True)
    G=[W,W[:3],W[3:]]
    with Pool(3) as p: S=p.starmap(J.fit,[([Z[w] for w in g],c) for g in G])
    for g,(q,dt) in zip(G,S): print(g,'own fit K',np.round(q[:4],1),'pos',np.round(q[7:],3),'turned from 0/10 fit %.2f deg'%np.degrees((Ro.from_rotvec(c[4:7]).inv()*Ro.from_rotvec(q[4:7])).magnitude()),'offsets ms',np.round(1e3*dt).astype(int))
