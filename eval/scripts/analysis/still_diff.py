"""Still agents published by one run and not by another, away from every annotated one: where, which class, how long. usage: pd_diff.py <gt.csv> <runA> <runB>"""
import sys,rosbag2_py as r,numpy as np,pandas as pd
from rclpy.serialization import deserialize_message as d
from rosidl_runtime_py.utilities import get_message
G=pd.read_csv(sys.argv[1]); G=G[G.track_id>=0]; T=np.sort(G.t_ns.unique()); by={t:g[['x','y']].values for t,g in G.groupby('t_ns')}
def load(p):
    R=r.SequentialReader(); R.open(r.StorageOptions(uri=p,storage_id=''),r.ConverterOptions('','')); Y={t.name:t.type for t in R.get_all_topics_and_types()}; R.set_filter(r.StorageFilter(topics=['/sins/tracker/tracks'])); o=[]
    while R.has_next():
        _,x,_=R.read_next(); m=d(x,get_message(Y['/sins/tracker/tracks'])); s=m.header.stamp.sec*10**9+m.header.stamp.nanosec; i=np.argmin(abs(T-s))
        if abs(T[i]-s)>2e7: continue
        for b in m.detections:
            h=[q.hypothesis.class_id for q in b.results]; p=b.bbox.center.position
            if not h or h[0]=='static' or h[0]=='tracked': continue
            near=np.min(np.hypot(*(by[T[i]]-[p.x,p.y]).T)) if len(by[T[i]]) else 99
            o.append((s,b.id,h[0],','.join(h[1:]),p.x,p.y,b.bbox.size.x,b.bbox.size.y,b.bbox.size.z,near))
    return pd.DataFrame(o,columns='t id st cls x y l w h near'.split())
A,B=load(sys.argv[2]),load(sys.argv[3]); t0=T[0]
for n,D in(('A',A),('B',B)): print(n,'rows',len(D),'far from GT:',D[D.near>1].st.value_counts().to_dict())
E=pd.concat([A.assign(run='A'),B.assign(run='B')]); E=E[E.near>1]; E['cx']=(E.x/1.5).round(); E['cy']=(E.y/1.5).round()
P=E.pivot_table(index=['cx','cy'],columns='run',values='t',aggfunc='count',fill_value=0); P['d']=P.B-P.A; P=P.reindex(P.d.abs().sort_values(ascending=False).index).head(8)
for (cx,cy),q in P.iterrows():
    e=E[(E.cx==cx)&(E.cy==cy)]; print('(%.0f,%.0f) A %d B %d | %s'%(cx*1.5,cy*1.5,q.A,q.B,' ; '.join('%s: %s %s size %.1fx%.1fx%.1f t %.0f-%.0f s, nearest GT %.1f m'%(k,g.st.mode()[0],g.cls.mode()[0],g.l.median(),g.w.median(),g.h.median(),(g.t.min()-t0)/1e9,(g.t.max()-t0)/1e9,g.near.median()) for k,g in e.groupby('run'))))
