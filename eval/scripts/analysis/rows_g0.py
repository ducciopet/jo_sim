"""Per-row table of G0 e3 (merged, 1 m) for the 17/12 follow-up analyses: every GT row (matched or not) with the
agent's own track (state, class) and own fused detection (source, class) within 0.5 m, and every unmatched pred row
with its class, track lifetime and box length. usage: rows.py OUTDIR"""
import os, sys
OUTD = sys.argv[1]; sys.argv = sys.argv[:1]
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import gap_vm2 as G
import numpy as np, pandas as pd
from concurrent.futures import ProcessPoolExecutor
D, CE, PM = G.D, G.CE, G.PM
MOV = {'person', 'bicycle', 'motorcycle', 'car', 'truck', 'bus'}

def boxes2(bag, topic):
    """like PM.boxes but keeps every hypothesis label (tracks: state + class; fused: source + class)."""
    from rosbags.highlevel import AnyReader
    from pathlib import Path
    T, B = [], []
    with AnyReader([Path(bag)], default_typestore=PM.typestore()) as r:
        for c, _, raw in r.messages([c for c in r.connections if c.topic == topic]):
            m = r.deserialize(raw, c.msgtype)
            B.append([(d.bbox.center.position.x, d.bbox.center.position.y, [h.hypothesis.class_id for h in d.results]) for d in m.detections])
            T.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    o = np.argsort(T); return np.array(T)[o], [B[i] for i in o]

def near(TT, TB, t, x, y, r=0.5):
    bs = PM.at(TT, TB, t); best = None
    for b in bs:
        d = np.hypot(b[0] - x, b[1] - y)
        if d <= r and (best is None or d < best[0]): best = (d, b[2])
    return best

def one(job):
    a, w, k = job
    run = D.N / a / f'{w}_r{k}' / f'{D.tag(a, k)}_v2_{D.win(w)}'
    A = D.args_e3(w, run)
    odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, fr, odom, CE.odom_ground_z(A.odom), A)
    raw = pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    fovt = {i: (g['t_ns'].to_numpy() / 1e9, (g['in_fov'].astype(str) == 'True').to_numpy()) for i, g in raw.sort_values('t_ns').groupby('track_id')}
    cfg = G.EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = G.make_grid(gt, cfg); GG = G.sample_gt(gt, grid, cfg); P = G.sample_pred(pred, grid, cfg)
    po = G.objects(pred)
    life = po.groupby('track_id')['t_ns'].agg(lambda s: (s.max() - s.min()) / 1e9).to_dict()
    pinfo = {(int(t), int(i)): (max(l, ww), c) for t, i, l, ww, c in zip(po['t_ns'], po['track_id'], po['l'], po['w'], po['class'].fillna('').astype(str))}
    pt = np.unique(po['t_ns'].to_numpy()) if len(po) else np.array([], int)
    TT, TB = boxes2(run, '/sins/tracker/tracks'); FT, FB = boxes2(run, '/sins/dbscan_detector/fused/detections3d')
    rows, fps = [], []
    for tg, gts, ps in zip(grid, GG, P):
        m, _ = G._match(gts, ps, 1.0); mg = {i for i, _, _ in m}; mp = {j for _, j, _ in m}
        j0 = np.searchsorted(pt / 1e9, tg + 1e-6) - 1; ptk = int(pt[j0]) if j0 >= 0 else None
        for i, (gid, x, y, st) in enumerate(gts):
            ft, fv = fovt.get(gid, (np.array([tg]), np.array([False])))
            tr = near(TT, TB, tg, x, y); fu = near(FT, FB, tg, x, y)
            rows.append(dict(w=w, k=k, t=round(tg - grid[0], 1), gid=gid, cls=G.ccls(cls.get(gid, '?')), moving=st == 'dynamic',
                             fov=bool(fv[int(np.argmin(np.abs(ft - tg)))]), matched=i in mg,
                             tr_state=tr[1][0] if tr else '', tr_cls=(tr[1][1] if tr and len(tr[1]) > 1 else ''),
                             fu_src=fu[1][0] if fu else '', fu_cls=(fu[1][1] if fu and len(fu[1]) > 1 else '')))
        for j, p in enumerate(ps):
            if j in mp: continue
            dg = min((np.hypot(p[1] - x, p[2] - y) for _, x, y, _ in gts), default=np.inf)
            L, c = pinfo.get((ptk, int(p[0])), (np.nan, '')) if ptk is not None else (np.nan, '')
            fps.append(dict(w=w, k=k, t=round(tg - grid[0], 1), pid=int(p[0]), state=p[3], dg=round(float(min(dg, 99)), 2), L=round(float(L), 2), pcls=c,
                            life=round(float(life.get(int(p[0]), 0)), 1)))
    return rows, fps

if __name__ == '__main__':
    reps = (1, 2, 3, 4, 6)
    jobs = [('G0', w, k) for w in G.WS for k in reps if (D.N / 'G0' / f'{w}_r{k}').is_dir()]
    with ProcessPoolExecutor(4) as ex: res = list(ex.map(one, jobs))
    pd.DataFrame([x for r, _ in res for x in r]).to_csv(OUTD + '/rows.csv.gz', index=False)
    pd.DataFrame([x for _, f in res for x in f]).to_csv(OUTD + '/fps.csv.gz', index=False)
    print('done', len(jobs))
