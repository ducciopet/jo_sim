# every input stream of the 18 windows: stamps, order, holes, doubles, arrival, pairing between streams
import numpy as np,rosbag2_py as rb,os,glob,sys; from multiprocessing import Pool; from rclpy.serialization import deserialize_message as de; from rosidl_runtime_py.utilities import get_message
D='/home/duccio/datasets_SINS/derived'
def one(w):
    root='frontcal_root' if w[:2] in('0_','10') else 'scan80_root'; B=f'{D}/{root}/derived/coda_windows/coda{w}'; out=[]; T={}
    for b in [B,B+('_stereo_tc' if w[:2]=='10' else '_stereo'),B+'_odom']:
        R=rb.SequentialReader(); R.open(rb.StorageOptions(uri=b,storage_id=''),rb.ConverterOptions('','')); ty={t.name:t.type for t in R.get_all_topics_and_types()}
        while R.has_next():
            k,x,a=R.read_next(); t=ty[k]
            if t=='tf2_msgs/msg/TFMessage':
                for f in de(x,get_message(t)).transforms: T.setdefault((os.path.basename(b),k,f.header.frame_id+'>'+f.child_frame_id),[]).append((f.header.stamp.sec+f.header.stamp.nanosec*1e-9,a*1e-9))
            else:
                import struct; sec,ns=struct.unpack('<iI',bytes(x[4:12])); T.setdefault((os.path.basename(b),k,''),[]).append((sec+ns*1e-9,a*1e-9))
    for k,v in T.items():
        v=np.array(v); s=v[:,0]; d=np.diff(s); 
        if len(s)<2: out.append((k,len(s),0,0,0,0,0,0)); continue
        out.append((k,len(s),1e3*np.median(d),1e3*d.max(),int((d<=0).sum()),int((d>1.5*np.median(d)).sum()),1e3*np.median(v[:,1]-s),1e3*np.percentile(v[:,1]-s,99)))
    return w,out,{k[1]:np.array(v)[:,0] for k,v in T.items() if not k[2]}
if __name__=='__main__':
    W='0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1 2_s1 2_s2 2_s3 2_s4 3_s1 3_s2 18_s1 18_s2 18_s3'.split()
    with Pool(9) as p:
        for w,o,T in p.map(one,W,chunksize=1):
            print('==',w)
            for k,n,m,mx,neg,ho,ar,a9 in o: print(f'  {k[1]:52s}{k[2]:34s} n {n:5d} step {m:6.1f} max {mx:7.1f} not-increasing {neg:3d} holes {ho:3d} arrival-stamp {ar:7.1f} p99 {a9:7.1f} ms')
            v=T.get('/velodyne_points')
            for k,s in T.items():
                if k=='/velodyne_points' or v is None or 'odom' in k: continue
                s=np.sort(s); g=[s[np.argmin(abs(s-t))]-t for t in v]; print(f'     nearest to the scan: {k:50s} median {1e3*np.median(g):6.1f} p10 {1e3*np.percentile(g,10):6.1f} p90 {1e3*np.percentile(g,90):6.1f}')
            for c in ('front','stereo'):
                q=[k for k in T if c in k and 'color/image' in k]; e=[k for k in T if c in k and ('depth' in k) and 'info' not in k]
                if q and e: a,b=T[q[0]],T[e[0]]; g=[1e3*(a[np.argmin(abs(a-t))]-t) for t in b]; print(f'     {c}: colour image nearest to each depth frame: |gap| median {np.median(np.abs(g)):.1f} p90 {np.percentile(np.abs(g),90):.1f} ms')
