"""Clutter FP of G0 (no GT within 2.5 m): the class carried by the matching /sins/tracker/tracks entry (0.5 m) and
track lifetime, to separate likely unannotated real agents (GT omissions) from our clutter. usage: fpcls.py OUTDIR"""
import os, sys
OUTD = sys.argv[1]
sys.path[:0] = ['eval', 'eval/scripts/analysis', os.path.dirname(os.path.abspath(__file__))]
import rows_g0 as RW
import numpy as np, pandas as pd
from concurrent.futures import ProcessPoolExecutor
G, D, CE = RW.G, RW.D, RW.CE
def one(job):
    a, w, k = job
    run = D.N / a / f'{w}_r{k}' / f'{D.tag(a, k)}_v2_{D.win(w)}'
    A = D.args_e3(w, run)
    odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A)
    pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, fr, odom, CE.odom_ground_z(A.odom), A)
    cfg = G.EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = G.make_grid(gt, cfg); GG = G.sample_gt(gt, grid, cfg); P = G.sample_pred(pred, grid, cfg)
    po = G.objects(pred); life = po.groupby('track_id')['t_ns'].agg(lambda s: (s.max() - s.min()) / 1e9).to_dict()
    TT, TB = RW.boxes2(run, '/sins/tracker/tracks')
    seen = {}; out = []
    for tg, gts, ps in zip(grid, GG, P):
        m, _ = G._match(gts, ps, 1.0); mp = {j for _, j, _ in m}
        for j, p in enumerate(ps):
            tr = RW.near(TT, TB, tg, p[1], p[2])
            c = tr[1][1] if tr and len(tr[1]) > 1 else ''
            if c: seen.setdefault(int(p[0]), set()).add(c)
            if j in mp: continue
            dg = min((np.hypot(p[1] - x, p[2] - y) for _, x, y, _ in gts), default=np.inf)
            if dg <= 2.5: continue
            out.append(dict(w=w, k=k, tg=float(tg), x=float(p[1]), y=float(p[2]), pid=int(p[0]), state=p[3], cls_now=c, life=round(float(life.get(int(p[0]), 0)), 1)))
    for o in out: o['cls_ever'] = '|'.join(sorted(seen.get(o['pid'], [])))
    raw = pd.read_csv(A.gt, keep_default_na=False); raw = raw[raw['track_id'] != -1]
    for c in ('x', 'y', 'l', 'w', 'yaw'): raw[c] = raw[c].astype(float)
    fts = np.unique(raw['t_ns'].to_numpy()) / 1e9; byt = {t: g for t, g in raw.groupby('t_ns')}
    for o in out:
        i = int(np.argmin(np.abs(fts - o['tg']))); g = byt.get(int(round(fts[i] * 1e9)))
        if g is None: g = raw[raw.t_ns == raw.t_ns.iloc[0]]
        best = ('', 99.0)
        for _, b in g.iterrows():
            cc, ss = np.cos(b.yaw), np.sin(b.yaw); dx, dy = o['x'] - b.x, o['y'] - b.y
            u, v = abs(cc * dx + ss * dy) - b.l / 2, abs(-ss * dx + cc * dy) - b.w / 2
            dbox = float(np.hypot(max(u, 0), max(v, 0)))
            if dbox < best[1]: best = (f"{b['class']}|L{max(b.l, b.w):.1f}", dbox)
        o['gt_box'], o['d_box'] = best[0], round(best[1], 2)
    return out
if __name__ == '__main__':
    reps = (1, 2, 3, 4, 6)
    jobs = [('G0', w, k) for w in G.WS for k in reps if (D.N / 'G0' / f'{w}_r{k}').is_dir()]
    with ProcessPoolExecutor(4) as ex: res = list(ex.map(one, jobs))
    pd.DataFrame([x for r in res for x in r]).to_csv(OUTD + '/fp_clutter_cls.csv.gz', index=False); print('done', len(jobs))
