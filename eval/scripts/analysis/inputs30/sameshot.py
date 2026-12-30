# which colour frame is the depth frame's own shot? horizontal shift between depth edges and colour edges for the colour frames around it, while the robot turns: at the same shot the shift does not depend on the turn rate
import cv2,numpy as np,rosbag2_py as rb; from rclpy.serialization import deserialize_message as de; from sensor_msgs.msg import Image; from nav_msgs.msg import Odometry; from multiprocessing import Pool
D='/home/duccio/datasets_SINS/derived/frontcal_root/derived/coda_windows/coda'
st=lambda x:int.from_bytes(x[4:8],'little')+int.from_bytes(x[8:12],'little')*1e-9
def rd(b,ks):
    R=rb.SequentialReader(); R.open(rb.StorageOptions(uri=b,storage_id='mcap'),rb.ConverterOptions('','')); R.set_filter(rb.StorageFilter(topics=ks))
    while R.has_next(): yield R.read_next()
def arr(m):
    n={'16UC1':(np.uint16,1),'32FC1':(np.float32,1),'rgb8':(np.uint8,3),'bgr8':(np.uint8,3),'mono8':(np.uint8,1)}[m.encoding]; a=np.frombuffer(bytes(m.data),n[0]).reshape(m.height,-1)[:,:m.width*n[1]]; return a.reshape(m.height,m.width,n[1]) if n[1]>1 else a
def feat(c=None,d=None):
    if c is not None: g=cv2.cvtColor(c,cv2.COLOR_BGR2GRAY).astype(np.float32); e=np.abs(cv2.Sobel(g,cv2.CV_32F,1,0)); e=np.minimum(e,150)
    else:
        z=d.astype(np.float32)*(1e-3 if d.dtype==np.uint16 else 1); z[~np.isfinite(z)]=0; v=(z>.3)&(z<15); L=np.where(v,np.log(np.maximum(z,.3)),0); e=np.abs(L[:,2:]-L[:,:-2]); e=np.pad(np.where(v[:,2:]&v[:,:-2]&(e>.15),1.,0),((0,0),(1,1))).astype(np.float32)
    e=cv2.GaussianBlur(e,(5,5),1.5); return e[40:500]
def sh(a,b,M=60):  # shift of b against a, px, score
    a=a-a.mean(); W=a.shape[1]; o=[(a[:,M:W-M]*(b[:,M+k:W-M+k]-b.mean())).sum()/np.sqrt((a[:,M:W-M]**2).sum()*((b[:,M+k:W-M+k]-b.mean())**2).sum()+1e-9) for k in range(-M,M+1)]; o=np.array(o); return int(o.argmax())-M,o.max()
def one(w):
    cv2.setNumThreads(1); O=[]
    for _,x,_ in rd(D+w+'_odom',['/odometry/filtered']): m=de(x,Odometry); q=m.pose.pose.orientation; O.append((st(x),np.arctan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))))
    O=np.array(O); y=np.unwrap(O[:,1]); r=np.gradient(y,O[:,0]); r=np.convolve(r,np.ones(3)/3,'same'); off=.18 if w[0]=='0' else .07; rate=lambda t:np.interp(t-off,O[:,0],r); C={}; Z={}
    for k,x,_ in rd(D+w,['/front_camera/camera/color/image_raw','/front_camera/camera/depth/image_rect_raw']):
        t=st(x)
        if abs(rate(t))<np.radians(5): continue
        if 'color' in k: C[t]=feat(c=arr(de(x,Image)))
        else: Z[t]=feat(d=arr(de(x,Image)))
    ct=np.array(sorted(C)); out=[]
    for t,z in Z.items():
        for j in np.where(abs(ct-t)<.25)[0]:
            s,q=sh(z,C[ct[j]])
            if abs(s)<58: out.append((t,ct[j]-t,s,q,rate(t)))
    return w,np.array(out)
if __name__=='__main__':
    with Pool(8) as p: A=p.map(one,'0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5'.split(),chunksize=1)
    np.savez(__import__('os').environ['SINS_SCRATCH']+'/t30/ss.npz',**{w:a for w,a in A})
    for w,a in A:
        if len(a)<40: print(w,'troppo pochi',len(a)); continue
        g=a[:,3]>np.median(a[:,3]); a=a[g]; best=None
        for f in np.arange(300,701,20):           # s = f*rate*(dt-t0)*sgn + c
            for sg in (1,-1):
                for t0 in np.arange(-.2,.2,.004):
                    p=sg*f*a[:,4]*(a[:,1]-t0); c=np.median(a[:,2]-p); e=np.minimum(abs(a[:,2]-p-c),12).mean()
                    if best is None or e<best[0]: best=(e,f,sg,t0,c)
        print(w,'n',len(a),'errore px %.1f | f %d segno %d | lo scatto del colore uguale alla profondita e a stamp profondita %+.0f ms | costante %.0f px'%(best[0],best[1],best[2],1e3*best[3],best[4]))
