import sys,numpy as np,rosbag2_py as r,hashlib; from rclpy.serialization import deserialize_message as de; from sensor_msgs.msg import PointCloud2
for w in ('3_s2','18_s1','10_s4'):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=__import__('os').environ['SINS_SCRATCH']+f'/pair/{w}/bag',storage_id=''),r.ConverterOptions('','')); A={}
    while R.has_next():
        k,x,_=R.read_next()
        if k.endswith('/leaves'): m=de(x,PointCloud2); t=m.header.stamp.sec*10**9+m.header.stamp.nanosec; A.setdefault(k[1:-7],{})[t]=(hashlib.md5(bytes(m.data)).hexdigest(),m.width)
    for a,b in (('old','old2'),('old','off'),('off','on')):
        X,Y=A.get(a,{}),A.get(b,{}); c=set(X)&set(Y); print(w,a,b,'frames',len(X),len(Y),'common',len(c),'identical',sum(X[t][0]==Y[t][0] for t in c),'points',sum(X[t][1] for t in c),sum(Y[t][1] for t in c))
