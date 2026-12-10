import numpy as np, sys
from PIL import Image, ImageDraw
from rosbags.highlevel import AnyReader
from pathlib import Path
T0=int(sys.argv[1]); W=sys.argv[2]; cam=sys.argv[3]; box=tuple(int(x) for x in sys.argv[4].split(','))
B=Path('bags/coda'); O='bags/smoke/overlay'
def T(p,q):
    x,y,z,w=q.x,q.y,q.z,q.w; M=np.eye(4)
    M[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    M[:3,3]=[p.x,p.y,p.z]; return M
tf={}; imgs=[]; K=None; scan=None
with AnyReader([B/W,B/(W+'_stereo')]) as r:
    for c in r.connections:
        if c.topic=='/tf_static':
            for con,t,raw in r.messages(connections=[c]):
                for x in r.deserialize(raw,con.msgtype).transforms: tf[(x.header.frame_id,x.child_frame_id)]=T(x.transform.translation,x.transform.rotation)
    for con,t,raw in r.messages(connections=[c for c in r.connections if c.topic in ('/velodyne_points',f'/{cam}/camera/color/image_raw',f'/{cam}/camera/color/camera_info')]):
        m=r.deserialize(raw,con.msgtype); s=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if con.topic.endswith('info'): K=np.array(m.k).reshape(3,3); continue
        if con.topic=='/velodyne_points':
            if abs(s-T0)<1e6: scan=np.frombuffer(m.data,dtype=np.float32).reshape(-1,4)[:,:3].copy()
        elif abs(s-T0)<160e6: imgs.append((s,np.frombuffer(m.data,dtype=np.uint8).reshape(m.height,m.width,-1)[...,:3].copy()))
Tcl=np.linalg.inv(tf[('velodyne',cam+'_depth_optical_frame')]@tf[(cam+'_depth_optical_frame',cam+'_color_optical_frame')])
pc=(Tcl@np.c_[scan,np.ones(len(scan))].T).T[:,:3]; pc=pc[(pc[:,2]>0.5)&(pc[:,2]<25)]
uv=(K@pc.T).T; uv=uv[:,:2]/uv[:,2:]
tiles=[]
for s,img in sorted(imgs,key=lambda x:x[0]):
    im=Image.fromarray(img); d=ImageDraw.Draw(im)
    for (u,v),z in zip(uv,pc[:,2]):
        c=int(255*min(z,25)/25); d.point((u,v),fill=(255,c,0))
    im=im.crop(box); im=im.resize((im.width*4,im.height*4),Image.NEAREST); d=ImageDraw.Draw(im); d.text((5,5),'%+d ms'%((s-T0)//10**6),fill=(255,255,0))
    tiles.append(im)
Wd=sum(t.width for t in tiles); H=max(t.height for t in tiles); out=Image.new('RGB',(Wd,H))
x=0
for t in tiles: out.paste(t,(x,0)); x+=t.width
out.save(f'{O}/all_{cam}.png'); print(f'{O}/all_{cam}.png', out.size)
