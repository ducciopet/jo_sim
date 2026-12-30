# age of the output that each grid compares with the annotation, per method and window (unseen + 11/12)
import sys, json, argparse, numpy as np, os
sys.path[:0]=['eval','eval/scripts/analysis']
os.environ['CODA_EVAL_CACHE']='bags/rescore_cache'
import rescore_e4 as E, coda_eval as C, pandas as pd, hashlib, pickle
from pathlib import Path
E.index()
S=Path('/media/duccio/KINGSTON/datasets_SINS/derived/rescore_30dec_frontcal/joint')
fs=[f for d in ('unseen_sins/all360','unseen_base/all360','lvdot_v3/all360','old_sins/all360','old_base/all360') for f in sorted((S/d).glob('*.json'))]
for f in fs:
    t=f.stem.split('_')[0]
    if t in ('S2r3','S2r4','S2r5','DBXF2','DBXF3','MDETF2','MDETF3') : continue
    c=json.load(open(f))['config']; run=E.fix(c['run']); m=c['method']
    try:
        if m=='sins': p=C.load_obstacles(run,c['topic'])[0]
        elif m in C.CSV_METHODS: p=C.load_csv_tracks(run)
        else:
            top,ids=C.BASELINES[m]
            if ids is None:
                st=Path(run).stat(); h=Path('bags/rescore_cache')/(hashlib.md5(f"{Path(run).resolve()}|{top}|{c['points_min_cluster']}|{st.st_size}".encode()).hexdigest()+'.pkl')
                if not h.exists(): print(f.stem,'nocache'); continue
                p=pickle.load(open(h,'rb'))
            else: p=C.load_marker_boxes(run,top,persistent_ids=ids)
    except Exception as e: print(f.stem,'ERR',repr(e)[:100]); continue
    ft=np.unique(p['t_ns'].to_numpy()); g=np.unique(pd.read_csv(E.fix(c['gt']),usecols=['t_ns'])['t_ns'].to_numpy())
    near=ft[np.clip(np.searchsorted(ft,g),1,len(ft)-1)]; prev=ft[np.clip(np.searchsorted(ft,g),1,len(ft)-1)-1]; dn=np.where(abs(near-g)<abs(prev-g),near-g,prev-g)
    grid=np.arange(g.min()/1e9,g.max()/1e9+1e-9,.1)
    age=lambda q:(lambda i:np.where(i<0,np.nan,q-ft[np.maximum(i,0)]/1e9))(np.searchsorted(ft/1e9,q,side='right')-1)*1e3
    af,as_=age(grid),age(g/1e9+5e-7)
    print(f"{f.stem:22s} scans {len(g):5d} grid {len(grid):5d} | nearest output - scan ms: med {np.median(dn)/1e6:8.4f} exact {np.mean(dn==0):.2f} just after(<5ms) {np.mean((dn>500)&(dn<5e6)):.2f} | age fixed med {np.nanmedian(af):6.1f} >50ms {np.mean(af>50):.2f} | scans med {np.nanmedian(as_):6.1f} >50ms {np.mean(as_>50):.2f}")
