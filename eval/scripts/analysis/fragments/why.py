# people found without fragments and missed with the 'near' ones: what the tracker has there
import numpy as np,pandas as pd,sys; sys.path.insert(0,__import__('os').environ['FRAG']); W=sys.argv[1:]; sys.argv=['x']; import mech; from multiprocessing import Pool
P=pd.read_csv(mech.F+'/people.csv.gz')
def one(w):
    it=w.replace('_w','_s'); T=mech.rd(f'{mech.F}/{it}/bag',['/none/tracks','/near/tracks']); D=mech.rd(__import__('os').environ['SINS_DERIVED']+f'/sins_final/dev/smallbox36_aw/coda/SC/{it}_r1/SC_v2_coda{it}',['/sins/dbscan_detector/fused/detections3d'])['/sins/dbscan_detector/fused/detections3d']; ts=np.array(sorted(set(T['/none/tracks'])&set(T['/near/tracks'])&set(D))); O=[]
    for r in P[(P.w==w)].itertuples():
        a,b=pd.notna(r.none),pd.notna(r.near)
        if a==b: continue
        t=ts[max(0,np.searchsorted(ts,r.t*1e9+1e6)-1)]; k=np.searchsorted(ts,t); f=lambda n:sorted([(np.hypot(o[0]-r.x,o[1]-r.y),o) for o in T[f'/{n}/tracks'][t] if np.hypot(o[0]-r.x,o[1]-r.y)<1],key=lambda e:e[0]); N,A=f('none'),f('near')
        rec=[any(np.hypot(o[0]-r.x,o[1]-r.y)<2.5 and o[2]*o[3]*o[4]<.02 for o in D[q]) for q in ts[max(0,k-30):k+1]]
        O.append(dict(w=w,id=r.id,kind='lost' if a else 'won',other='no track' if not (A if a else N) else 'track '+(A if a else N)[0][1][6],frag_3s=any(rec),n_none=len(N),n_near=len(A)))
    return O
if __name__=='__main__':
    with Pool(9) as p: X=pd.DataFrame(sum(p.map(one,W,chunksize=1),[]))
    print(X.groupby(['kind','other','frag_3s']).size().to_string()); print(X.groupby('kind')[['n_none','n_near']].mean()); print(X[X.kind=='lost'].groupby(['w','id','other']).size().sort_values(ascending=False).head(10).to_string())
