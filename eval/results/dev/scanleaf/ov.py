import numpy as np, sys
from PIL import Image, ImageDraw
from rosbags.highlevel import AnyReader
from pathlib import Path
T0=int(sys.argv[1]); GT=np.array([float(sys.argv[2]),float(sys.argv[3])]); W=sys.argv[4]
B=Path('/home/duccio/Desktop/jo_sim_sins/bags/coda'); O='/home/duccio/Desktop/jo_sim_sins/bags/smoke/overlay'
def T(p,q):
    x,y,z,w=q.x,q.y,q.z,q.w; M=np.eye(4)
    M[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    M[:3,3]=[p.x,p.y,p.z]; return M
tf={}
with AnyReader([B/W,B/(W+'_stereo'),B/(W+'_odom')]) as r:
    for c in r.connections:
        if c.topic=='/tf_static':
            for con,t,raw in r.messages(connections=[c]):
                for x in r.deserialize(raw,con.msgtype).transforms: tf[(x.header.frame_id,x.child_frame_id)]=T(x.transform.translation,x.transform.rotation)
    od=[]
    for con,t,raw in r.messages(connections=[c for c in r.connections if c.topic=='/odometry/filtered']):
        m=r.deserialize(raw,con.msgtype); od.append((m.header.stamp.sec*10**9+m.header.stamp.nanosec,T(m.pose.pose.position,m.pose.pose.orientation)))
    k=int(np.argmin([abs(o[0]-T0) for o in od])); To=od[k][1]
    scan=None; imgs={}
    for con,t,raw in r.messages(connections=[c for c in r.connections if c.topic in ('/velodyne_points','/front_camera/camera/color/image_raw','/stereo_camera/camera/color/image_raw')]):
        m=r.deserialize(raw,con.msgtype); s=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if con.topic=='/velodyne_points':
            if abs(s-T0)<1e6: scan=np.frombuffer(m.data,dtype=np.float32).reshape(-1,4)[:,:3]
        elif abs(s-T0)<120e6: imgs.setdefault(con.topic,[]).append((s,m))
Tgl=To@tf[('base_link','velodyne')]
pg=(Tgl@np.c_[scan,np.ones(len(scan))].T).T[:,:3]
sel=np.linalg.norm(pg[:,:2]-GT,axis=1)<0.9
print('person points',sel.sum(),'z %.2f..%.2f'%(pg[sel,2].min(),pg[sel,2].max()))
for top,L in imgs.items():
    cam='front_camera' if 'front' in top else 'stereo_camera'
    Tlc=tf[('velodyne',cam+'_depth_optical_frame')]@tf[(cam+'_depth_optical_frame',cam+'_color_optical_frame')]
    K={'front_camera':np.array([[569.8,-9.1,439.3],[0,565.5,360.6],[0,0,1]]),'stereo_camera':np.array([[769.3,0,626.1],[0,769.3,525.5],[0,0,1]])}[cam]
    pc=(np.linalg.inv(Tlc)@np.c_[scan,np.ones(len(scan))].T).T[:,:3]
    ok=pc[:,2]>0.3; uv=(K@pc[ok].T).T; uv=uv[:,:2]/uv[:,2:]; sl=sel[ok]; uu=uv[sl]
    for s,m in L:
        img=np.frombuffer(m.data,dtype=np.uint8).reshape(m.height,m.width,-1).copy()
        if m.encoding.startswith('bgr'): img=np.ascontiguousarray(img[...,::-1])
        im=Image.fromarray(img[...,:3]); d=ImageDraw.Draw(im)
        for u,v in uu: d.ellipse([u-2,v-2,u+2,v+2],fill=(255,0,0))
        if len(uu):
            x0,y0=uu.min(0).astype(int); x1,y1=uu.max(0).astype(int)
            crop=im.crop((max(0,x0-100),max(0,y0-100),x1+100,y1+100)); crop=crop.resize((crop.width*2,crop.height*2))
            fn='%s/person_%s_%+dms.png'%(O,cam,(s-T0)//1000000); crop.save(fn); print(fn,'image-scan ms %.1f'%((s-T0)/1e6),'pts px box',x0,y0,x1,y1)
