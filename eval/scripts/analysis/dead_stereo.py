import os,re,collections,json,statistics as st
R=os.path.expanduser('~/datasets_SINS/derived/'); A=collections.defaultdict(list)
for top in ('sins_final_v2','sins_final'):
  for d,_,f in os.walk(R+top):
    if 'det.log' not in f: continue
    t=open(d+'/det.log',errors='replace').read(); p=d.replace(R,'').split('/')
    if not re.search(r'\[stereo_camera\] depth \(aligned',t): continue
    item=next(x for x in p if re.search(r'_r\d+',x)); w=re.sub(r'_r\d+.*','',item); grp='/'.join(p[:p.index(item)])
    lt=len(re.findall(r'\[stereo_camera\] camera timing',t)); tf=bool(re.search(r'Cached static TF base_link -> stereo_camera_depth',t)); cl=[float(x) for x in re.findall(r'stereo_camera_yolo: pts=([0-9.]+)',t)]; raw=[float(x) for x in re.findall(r'\| stereo_camera: pts=([0-9.]+)',t)]
    sl=os.path.join(d,'stereo.log'); s=open(sl,errors='replace').read() if os.path.exists(sl) else ''; pr=len(re.findall('ms/pair',s))
    A[grp,w].append((item,lt,tf,sum(cl),pr))
n=sum(map(len,A.values())); print('runs',n); G=collections.Counter(g for g,w in A for _ in A[g,w]); bad=collections.defaultdict(list)
for (g,w),v in sorted(A.items()):
    for x in v:
        if x[1]==0: bad[g].append((x,'healthy camera-timing counts',[y[1] for y in v if y is not x]))
for g in sorted(G): print(g,'runs',G[g],'dead stereo',len(bad[g])); [print('    ',b) for b in bad[g]]
print('disagreement timing==0 vs TF never cached:',sum((x[1]==0)!=(not x[2]) for v in A.values() for x in v))
