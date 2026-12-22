import sys,collections; sys.path[:0]=['eval']
from pathlib import Path
import numpy as np,pandas as pd,cv2
from rosbags.highlevel import AnyReader
from harness.ros_io import typestore,stamp_ns,load_obstacles
D='/home/duccio/datasets_SINS/derived/coda_windows/'; RUN='/home/duccio/datasets_SINS/derived/sins_final/dev/pairsplit2_aw/coda/PS2/'
def M(t,q):
    x,y,z,w=q.x,q.y,q.z,q.w; T=np.eye(4)
    T[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]; T[:3,3]=[t.x,t.y,t.z]; return T
import pickle
ST=pickle.load(open('/scr/static.pkl','rb'))
def static(b,k): return [(None,None,x) for x in ST[b]]
P=[('10_w1',-58.9,143.1,5.6,17.4),('10_w1',-57.1,132.7,5.5,9.7),('16_w1',58.5,88.0,31.8,39.9),('w1',-25.1,33.4,17.2,31.7),('10_w4',-71.0,231.0,3.2,19.6),('w1',-29.7,43.9,34.1,39.3),('10_w1',-54.1,135.2,6.3,8.6),('10_w1',-67.1,142.4,8,19.7)]
rows=pd.read_csv('eval/results/dev/fp_kinds_22dec/rows.csv.gz',keep_default_na=False)
for w in dict.fromkeys(p[0] for p in P):
    c=w if '_' in w else '0_'+w; sb=D+f'coda{c}_stereo'+('_tc' if c.startswith('10_') else '')
    E={}; odo=[]; K=None; ims=[]
    for b in (D+f'coda{c}',D+f'coda{c}_odom',sb):
        with AnyReader([Path(b)],default_typestore=typestore()) as r:
            for k in r.connections:
                if 'TFMessage' in k.msgtype and 'static' in k.topic or 'Odometry' in k.msgtype or k.topic=='/stereo_camera/camera/color/camera_info':
                    for _,_,raw in (r.messages([k]) if 'static' not in k.topic else static(b,k)):
                        m=r.deserialize(raw,k.msgtype)
                        if 'TFM' in k.msgtype:
                            for t in m.transforms: E[t.header.frame_id,t.child_frame_id]=M(t.transform.translation,t.transform.rotation)
                        elif 'Odo' in k.msgtype: odo.append((stamp_ns(m.header)/1e9,m.child_frame_id,M(m.pose.pose.position,m.pose.pose.orientation)))
                        else: K=np.array(m.k).reshape(3,3); break
    if w=='10_w1': print(list(E),odo[0][1])
    G=collections.defaultdict(list)
    for (a,b),T in E.items(): G[a].append((b,T)); G[b].append((a,np.linalg.inv(T)))
    def chain(a,b):
        q=[(a,np.eye(4))]; seen={a}
        for n,T in q:
            if n==b: return T
            for m,U in G[n]:
                if m not in seen: seen.add(m); q.append((m,T@U))
    cam=[x for x in {y for e in E for y in e} if x.startswith('stereo') and 'color' in x and 'optical' in x][0]; B=chain(odo[0][1],cam); assert B is not None,(cam,odo[0][1])
    ot=np.array([o[0] for o in odo]); raw=pd.read_csv(D+f'coda{c}_gt.csv',keep_default_na=False); t0=raw.t_ns.min()/1e9
    obs=load_obstacles(RUN+f'{w}_r1/PS2_v2_coda{c}')[0]
    for pi,(ww,x,y,a,b) in enumerate(P):
        if ww!=w: continue
        g=raw[raw['class']!=''].astype({'x':float,'y':float,'l':float,'w':float,'yaw':float}); g=g[((g.t_ns/1e9-t0)>a-1)&((g.t_ns/1e9-t0)<b+1)]
        dx,dy=x-g.x,y-g.y; u=np.maximum(abs(np.cos(g.yaw)*dx+np.sin(g.yaw)*dy)-g.l/2,0); v=np.maximum(abs(-np.sin(g.yaw)*dx+np.cos(g.yaw)*dy)-g.w/2,0); g=g.assign(gap=np.hypot(u,v)); n=g.groupby(['track_id','class']).agg(gap=('gap','min'),l=('l','median')).sort_values('gap').head(2)
        o=obs[(np.hypot(obs.x-x,obs.y-y)<1.5)]; z=o.z.median(); L=o[['l','w','h']].median().to_numpy()
        best=[]
        with AnyReader([Path(sb)],default_typestore=typestore()) as r:
            k=[k for k in r.connections if k.topic=='/stereo_camera/camera/color/image_raw']
            for _,_,rr in r.messages(k):
                m=r.deserialize(rr,k[0].msgtype); t=stamp_ns(m.header)/1e9; T=odo[int(np.argmin(abs(ot-t)))][2]@B; q=np.linalg.inv(T)@[x,y,z,1]
                if q[2]<2 or q[2]>25: continue
                uv=K@q[:3]/q[2]
                if 80<uv[0]<m.width-80 and 60<uv[1]<m.height-60: best.append((abs(q[2]-9),t,q,uv,m))
        print(w,(x,y),'z',round(z,2),'size',L.round(2),'nearest GT boxes',n.reset_index().values.tolist(),'frames in view',len(best))
        if not best: continue
        _,t,q,uv,m=min(best,key=lambda e:e[0]); im=np.asarray(m.data,np.uint8).reshape(m.height,m.width,3)[...,::-1].copy()
        r_=int(K[0,0]*max(L[0],L[1])/2/q[2])+8; h_=int(K[1,1]*L[2]/2/q[2])+8; U,V=int(uv[0]),int(uv[1]); cv2.rectangle(im,(U-r_,V-h_),(U+r_,V+h_),(0,0,255),2)
        cv2.putText(im,f'{pi}: {w} t={t-t0:.1f}s d={q[2]:.1f}m',(10,40),0,1.2,(0,0,255),3); cv2.imwrite(f'/scr/img/p{pi}.jpg',cv2.resize(im,(612,512)))
