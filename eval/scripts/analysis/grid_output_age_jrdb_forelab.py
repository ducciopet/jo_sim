import json,glob,sys,os,numpy as np,pandas as pd
sys.path[:0]=['eval','eval/scripts/analysis']; import rescore_e4 as E, coda_eval as C; E.index()
S='/media/duccio/KINGSTON/datasets_SINS/derived/rescore_30dec_frontcal/joint/'
for pat in ('forelab/all360/*.json','jrdb_sins/all360/S2_*.json','jrdb_st/all360/*.json','jrdb_base/all360/*F_*.json'):
    for f in sorted(glob.glob(S+pat)):
        j=json.load(open(f)); c=j['config']; g=np.unique(pd.read_csv(E.fix(c['gt']),usecols=['t_ns'])['t_ns'].to_numpy()); d=np.diff(g)/1e6
        grid=np.arange(g.min()/1e9,g.max()/1e9+1e-9,.1)
        m=c['method']; run=E.fix(c['run']); a=''
        try:
            if m=='sins': p=C.load_obstacles(run,c['topic'])[0]
            elif m in C.CSV_METHODS: p=C.load_csv_tracks(run)
            else:
                top,ids=C.BASELINES[m]
                if ids is None: raise ValueError('points')
                p=C.load_marker_boxes(run,top,persistent_ids=ids)
            ft=np.unique(p['t_ns'].to_numpy())/1e9
            def age(q): i=np.searchsorted(ft,q,side='right')-1; return np.where(i<0,np.nan,q-ft[np.maximum(i,0)])*1e3
            x,y=age(grid),age(g/1e9+5e-7); a=f'age fixed med {np.nanmedian(x):.1f} >50 {np.mean(x>50):.2f} | scans med {np.nanmedian(y):.1f} >50 {np.mean(y>50):.2f}'
        except Exception as e: a=repr(e)[:60]
        gi=np.searchsorted(g/1e9,grid+5e-7,side='right')-1; lag=(grid-g[np.maximum(gi,0)]/1e9)*1e3
        print(os.path.basename(f)[:28].ljust(28),f'GT {len(g)} step ms med {np.median(d):.1f} [{d.min():.1f},{d.max():.1f}] grid {len(grid)} frames_scored {j["metrics"]["merged"]["num_frames"]} | grid - last annotated ms med {np.median(lag):.1f} | {a}',flush=True)
