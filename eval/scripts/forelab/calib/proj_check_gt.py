import io, numpy as np, pandas as pd
from pathlib import Path
from PIL import Image, ImageDraw
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation as R
FL=Path('/home/duccio/Desktop/jo_sim_sins/bags/forelab_loq'); seq='steady'; T0=1797344410336839680; BASE_H=0.373
def T(p,q): M=np.eye(4); M[:3,:3]=R.from_quat([q.x,q.y,q.z,q.w]).as_matrix(); M[:3,3]=[p.x,p.y,p.z]; return M
tfs={}; K=None; best=None
with AnyReader([FL/f'forelab_{seq}']) as r:
    for c,t,raw in r.messages([c for c in r.connections if c.topic in('/tf_static','/front_camera/camera/color/camera_info')]):
        m=r.deserialize(raw,c.msgtype)
        if c.topic=='/tf_static':
            for tr in m.transforms: tfs[tr.child_frame_id]=(tr.header.frame_id,T(tr.transform.translation,tr.transform.rotation))
        elif K is None: K=np.array(m.k).reshape(3,3)
        if K is not None and 'velodyne' in tfs and 'front_camera_color_optical_frame' in tfs: break
    for c,t,raw in r.messages([c for c in r.connections if c.topic=='/front_camera/camera/color/image_raw/compressed'],start=T0-3*10**8,stop=T0+3*10**8):
        m=r.deserialize(raw,c.msgtype); ts=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if best is None or abs(ts-T0)<abs(best[0]-T0): best=(ts,bytes(m.data))
odo=[]
with AnyReader([FL/f'odom_forelab_{seq}']) as r:
    for c,t,raw in r.messages([c for c in r.connections if c.topic=='/odometry/filtered']):
        m=r.deserialize(raw,c.msgtype); odo.append((m.header.stamp.sec*10**9+m.header.stamp.nanosec,T(m.pose.pose.position,m.pose.pose.orientation)))
def chain(f):
    M=np.eye(4)
    while f!='base_link': p,Tp=tfs[f]; M,f=Tp@M,p
    return M
Tbv_tf=chain('velodyne'); Tbd_tf=chain('front_camera_depth_optical_frame'); Tbc_tf=chain('front_camera_color_optical_frame')
T_d_c=np.linalg.inv(Tbd_tf)@Tbc_tf
nl=np.array([0.0196,0.0051,0.9998]); nl/=np.linalg.norm(nl)
# R_bv maps velodyne vectors to base: floor normal -> +z (minimal rotation), yaw kept
v=np.cross(nl,[0,0,1]); s=np.linalg.norm(v); c=nl[2]; Vx=np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]]); Rbv=np.eye(3)+Vx+Vx@Vx*((1-c)/s**2)
Tbv=np.eye(4); Tbv[:3,:3]=Rbv@Tbv_tf[:3,:3]; Tbv[:3,3]=[Tbv_tf[0,3],Tbv_tf[1,3],1.079-BASE_H]
Tvd=np.load(FL/'T_velodyne_depthopt_corrected_steady.npy')
Tbc_new=Tbv@Tvd@T_d_c
print('camera in base: tf',np.round(Tbc_tf[:3,3],3),'new',np.round(Tbc_new[:3,3],3)); print('cam rpy tf',np.round(R.from_matrix(Tbc_tf[:3,:3]).as_euler('xyz',degrees=True),2),'new',np.round(R.from_matrix(Tbc_new[:3,:3]).as_euler('xyz',degrees=True),2))
ts,jpg=best; img=Image.open(io.BytesIO(jpg)).convert('RGB')
j=int(np.argmin([abs(o[0]-ts) for o in odo])); g=pd.read_csv(FL/f'prepared_lever/forelab_{seq}_gt.csv'); g=g[g.track_id>=0]; tg=g.t_ns.unique()[np.argmin(np.abs(g.t_ns.unique()-ts))]; g=g[g.t_ns==tg]
dr=ImageDraw.Draw(img)
for Tbc,col in ((Tbc_tf,(255,0,0)),(Tbc_new,(0,255,0))):
    Tco=np.linalg.inv(odo[j][1]@Tbc)
    for q in g.itertuples():
        pts=np.array([[q.x,q.y,0-BASE_H,1],[q.x,q.y,q.h-BASE_H,1]]); pc=(Tco@pts.T)[:3]
        if (pc[2]<0.3).any(): continue
        uv=(K@pc)[:2]/pc[2]; dr.line([tuple(uv[:,0]),tuple(uv[:,1])],fill=col,width=4); print(col[:2],'foot',np.round(uv[:,0]),'head',np.round(uv[:,1]))
# privacy: pixelate the faces region coarsely before saving the check image
a=np.array(img)
for y0,y1,x0,x1 in ((100,260,380,520),(110,260,730,880)):
    blk=a[y0:y1,x0:x1]; a[y0:y1,x0:x1]=np.asarray(Image.fromarray(blk).resize((6,6)).resize((x1-x0,y1-y0),Image.NEAREST))
Image.fromarray(a).save('/tmp/claude-1000/-home-duccio-Desktop-jo-sim-sins/6b5f28fe-4bd1-41ab-95fb-b1ee18ac2c62/scratchpad/projcheck.png')
