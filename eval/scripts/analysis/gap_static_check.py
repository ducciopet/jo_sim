import os, sys
OUTD = sys.argv[1]; sys.argv = sys.argv[:1]
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import gap_vm2 as G
import numpy as np, pandas as pd
from concurrent.futures import ProcessPoolExecutor
D, CE, PM = G.D, G.CE, G.PM
def one(job):
    a, w, k = job
    run = D.N / a / f'{w}_r{k}' / f'{D.tag(a, k)}_v2_{D.win(w)}'
    A = D.args_e3(w, run)
    odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, fr, odom, CE.odom_ground_z(A.odom), A)
    raw = pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    cls = raw.groupby('track_id')['class'].first().to_dict()
    cfg = G.EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = G.make_grid(gt, cfg); GG = G.sample_gt(gt, grid, cfg); P = G.sample_pred(pred, grid, cfg)
    po = G.objects(pred)
    pbox = {(int(t), int(i)): (x, y, l, ww, yw) for t, i, x, y, l, ww, yw in zip(po['t_ns'], po['track_id'], po['x'], po['y'], po['l'], po['w'], po['yaw'])}
    pt = np.unique(po['t_ns'].to_numpy()) if len(po) else np.array([], int)
    TT, TB = PM.boxes(run, '/sins/tracker/tracks')
    out = []
    for tg, gts, ps in zip(grid, GG, P):
        m, _ = G._match(gts, ps, 1.0); mg = {i for i, _, _ in m}; mp = {j: i for i, j, _ in m}
        j0 = np.searchsorted(pt / 1e9, tg + 1e-6) - 1; ptk = int(pt[j0]) if j0 >= 0 else None
        for i, (gid, x, y, st) in enumerate(gts):
            if i in mg: continue
            dd = [np.hypot(p[1] - x, p[2] - y) for p in ps]; skip = False
            for j, p in enumerate(ps):
                b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
                if (b and PM.contains(b, x, y)) or (dd[j] <= 1.0 and j in mp and mp[j] != i): skip = True; break
            if skip or any(1.0 < q <= 2.5 for q in dd): continue
            tr = [b for b in PM.at(TT, TB, tg) if np.hypot(b[0] - x, b[1] - y) <= 1.0 or PM.contains(b, x, y)]
            stt = [b for b in tr if b[5] == 'static']
            if not stt: continue
            near = [b for b in stt if np.hypot(b[0] - x, b[1] - y) <= 1.0]
            b = min(stt, key=lambda b: np.hypot(b[0] - x, b[1] - y))
            L = max(b[2], b[3])
            out.append(dict(w=w, k=k, gid=gid, cls=G.ccls(cls.get(gid, '?')), moving=st == 'dynamic', d=round(float(np.hypot(b[0]-x, b[1]-y)), 2), L=round(float(L), 2),
                            kind='own-size static box within 1 m' if near and L <= 3.0 else ('big static box (>3 m) contains it' if L > 3.0 else 'static box contains it, centre >1 m')))
    return out
if __name__ == '__main__':
    reps = (1, 2, 3, 4, 6)
    jobs = [('G0', w, k) for w in G.WS for k in reps if (D.N / 'G0' / f'{w}_r{k}').is_dir()]
    with ProcessPoolExecutor(4) as ex: res = list(ex.map(one, jobs))
    df = pd.DataFrame([x for r in res for x in r]); n = len(reps)
    df.to_csv(OUTD + '/static.csv', index=False)
    print('jobs', len(jobs), 'total/rep', len(df) / n); print((df.groupby('kind').size() / n).round(1).to_string())
    print((df.groupby(['cls', 'moving', 'kind']).size() / n).unstack().fillna(0).round(1).to_string())
    print((df.groupby(['w', 'kind']).size() / n).unstack().fillna(0).round(1).to_string())
    print('GT ids with static FN per rep', df.groupby('k').gid.nunique().to_dict())
    print(df.L.describe().round(2).to_string())
