# how often published boxes near annotated moving pedestrians out of view sit just above the 0.02 m3 floor, and box height vs person height, all windows, rep 1
src=open('/scr/p24.py').read(); exec(open('/scr/raw.py').read().split('Q=pd.read_csv')[0]); from harness.ros_io import yaw_from_quat
def f(w):
    c=w if '_' in w else '0_'+w; g=pd.read_csv(R+f'coda{c}_gt.csv',keep_default_na=False); g=g[(g['class']=='Pedestrian')&(g.in_fov.astype(str)=='False')]; G={t:q[['x','y','z','h','range','npts','track_id']].to_numpy(float) for t,q in g.groupby('t_ns')}; k=np.array(sorted(G)); o=[]; T0=pd.read_csv(R+f'coda{c}_gt.csv',usecols=['t_ns']).t_ns.min()
    with AnyReader([Path(f'/home/duccio/datasets_SINS/derived/sins_final/dev/pairsplit2_aw/coda/PS2/{w}_r1/PS2_v2_coda{c}')],default_typestore=TS) as r:
        for x,_,b in r.messages([x for x in r.connections if x.topic=='/sins/dbscan_detector/fused/detections3d']):
            m=r.deserialize(b,x.msgtype); s=stamp_ns(m.header); t=k[np.argmin(abs(k-s))]
            if abs(t-s)>5e6: continue
            E=np.array([(d.bbox.center.position.x,d.bbox.center.position.y,d.bbox.center.position.z,d.bbox.size.x,d.bbox.size.y,d.bbox.size.z) for d in m.detections])
            for p in G[t]:
                if not 1.2<p[4]<20 or p[5]<8: continue
                d=np.hypot(E[:,0]-p[0],E[:,1]-p[1]); i=d.argmin(); e=E[i]; fl=p[2]-p[3]/2; o.append((w,int(p[6]),(s-T0)/1e9,p[4],p[5],d[i]<.5,e[3]*e[4]*e[5],e[5],e[2]-e[5]/2-fl,e[2]+e[5]/2-fl,p[3]))
    return o
with Pool(9) as p: D=pd.DataFrame([r for x in p.imap_unordered(f,['w1','w2','w3','10_w1','10_w2','10_w3','10_w4','10_w5','16_w1']) for r in x],columns='w id t range npts det vol h bottom top gth'.split())
pd.set_option('display.width',200); q=D[D.det]; q=q.assign(cut=q.bottom>.5); print('detected pedestrian rows out of view with the box starting > 0.5 m above the feet:', int(q.cut.sum()),'of',len(q)); print(q.groupby('w').cut.agg(['sum','size','mean']).round(3).to_string())
print(q[q.cut].groupby(['w','id']).agg(n=('t','size'),t0=('t','min'),t1=('t','max'),bottom=('bottom','median'),range=('range','median'),h=('h','median')).sort_values('n',ascending=False).head(12).round(1).to_string())
c=q[q.cut].groupby(['w','id']).size(); big=c[c>=10].index; e=D.set_index(['w','id']); e=e[e.index.isin(big)]; print('miss rate of those agents',round(1-e.det.mean(),3),'others',round(1-D.set_index(['w','id'])[~D.set_index(['w','id']).index.isin(big)].det.mean(),3))