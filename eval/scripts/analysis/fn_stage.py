import os, sys
os.chdir('/home/punk-opc/Desktop/jo_sim_sins')
sys.path[:0] = ['eval', 'eval/scripts/analysis']
os.environ['GAPARMS'] = 'G0'; REPS_ARG = sys.argv[1:]; sys.argv = sys.argv[:1]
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
    ann = {i: (g['t_ns'].to_numpy()/1e9, g['npts'].astype(float).to_numpy(), (g['in_fov'].astype(str)=='True').to_numpy()) for i, g in raw.sort_values('t_ns').groupby('track_id')}
    cfg = G.EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = G.make_grid(gt, cfg); GG = G.sample_gt(gt, grid, cfg); P = G.sample_pred(pred, grid, cfg)
    po = G.objects(pred)
    pbox = {(int(t), int(i)): (x, y, l, ww, yw) for t, i, x, y, l, ww, yw in zip(po['t_ns'], po['track_id'], po['x'], po['y'], po['l'], po['w'], po['yaw'])}
    pt = np.unique(po['t_ns'].to_numpy()) if len(po) else np.array([], int)
    TT, TB = PM.boxes(run, '/sins/tracker/tracks'); DT, DB = PM.boxes(run, '/sins/dbscan_detector/fused/detections3d')
    rows = []; ngt = 0; ntp = 0
    for tg, gts, ps in zip(grid, GG, P):
        m, _ = G._match(gts, ps, 1.0); mg = {i for i, _, _ in m}; mp = {j: i for i, j, _ in m}
        ngt += len(gts); ntp += len(m)
        j0 = np.searchsorted(pt / 1e9, tg + 1e-6) - 1; ptk = int(pt[j0]) if j0 >= 0 else None
        xy = np.array([[g[1], g[2]] for g in gts]) if gts else np.zeros((0, 2))
        for i, (gid, x, y, st) in enumerate(gts):
            if i in mg: continue
            dd = [np.hypot(p[1] - x, p[2] - y) for p in ps]; prox = 'none'
            for j, p in enumerate(ps):
                b = pbox.get((ptk, int(p[0]))) if ptk is not None else None
                if (b and PM.contains(b, x, y)) or (dd[j] <= 1.0 and j in mp and mp[j] != i): prox = 'swallowed'; break
            if prox == 'none' and any(1.0 < q <= 2.5 for q in dd): prox = 'displaced'
            tr = [b for b in PM.at(TT, TB, tg) if np.hypot(b[0] - x, b[1] - y) <= 1.0 or PM.contains(b, x, y)]
            de = [b for b in PM.at(DT, DB, tg) if np.hypot(b[0] - x, b[1] - y) <= 1.0 or PM.contains(b, x, y)]
            # own detection: nearest fused detection within 0.5 m (tighter, so a neighbour's box does not count)
            de05 = [b for b in PM.at(DT, DB, tg) if np.hypot(b[0] - x, b[1] - y) <= 0.5]
            stage = 'static track' if any(b[5] == 'static' for b in tr) else ('D/PD track unpub' if tr else ('det only' if de else 'nothing'))
            tr5 = [b for b in PM.at(TT, TB, tg) if np.hypot(b[0] - x, b[1] - y) <= 0.5]
            stage05 = 'static track' if any(b[5] == 'static' for b in tr5) else ('D/PD track' if tr5 else ('det only' if de05 else 'nothing'))
            ft, npt, fv = ann[gid]; q = int(np.argmin(np.abs(ft - tg)))
            nn = np.sort(np.hypot(xy[:, 0] - x, xy[:, 1] - y))[1] if len(xy) > 1 else np.inf
            rows.append(dict(w=w, k=k, gid=gid, cls=G.ccls(cls.get(gid, '?')), moving=st == 'dynamic', fov=bool(fv[q]), npts=npt[q],
                             prox=prox, stage=stage, stage05=stage05, own_det05=bool(de05), nn_gt=round(float(nn), 2)))
    return rows, (w, k, ngt, ntp)
if __name__ == '__main__':
    reps = [int(x) for x in REPS_ARG] or [1]
    jobs = [('G0', w, k) for w in G.WS for k in reps]
    with ProcessPoolExecutor(4) as ex: res = list(ex.map(one, jobs))
    df = pd.DataFrame([x for r, _ in res for x in r]); tot = pd.DataFrame([t for _, t in res], columns=['w', 'k', 'ngt', 'ntp'])
    out = '/tmp/claude-1000/-home-punk-opc-Desktop-jo-sim-sins/ba77d7c3-e0d3-4f13-b8a9-58cd3390ec55/scratchpad/agentA/'
    df.to_csv(out + 'fn_stage.csv', index=False); tot.to_csv(out + 'gt_tot.csv', index=False)
    print(tot)
