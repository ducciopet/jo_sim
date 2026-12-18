#!/usr/bin/env python3
"""How much does coda_eval.filter_pred's order cost? Today predictions inside an ignore region (1 m disc of an ignored GT row,
or its box for near rows) or outside range/min_range are dropped BEFORE matching, so a correct prediction of a scored agent standing
next to an ignored object is lost (lab_queue s.103). Variant: match scored GT against all predictions (only the height filter kept),
then apply the ignore/range filter to the UNMATCHED predictions only (variant A, upper bound: a prediction on the ignored object
next to a scored agent can be credited to the agent). Variant B (fair): match all predictions jointly against scored GT AND the
ignored GT rows of that frame; predictions matched to an ignored row are dropped, those matched to scored GT are TP. Counts FN and FP per run for both orders (IDSW not recomputed).
G0 vehmem2 reps 1 2 3 4 6, e3 merged 1 m. usage: evalfilter_variant.py OUTDIR"""
import os, sys, copy
OUTD = sys.argv[1]; sys.argv = sys.argv[:1]
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import gap_vm2 as G
import numpy as np, pandas as pd
from concurrent.futures import ProcessPoolExecutor
D, CE = G.D, G.CE
def one(job):
    a, w, k = job
    run = D.N / a / f'{w}_r{k}' / f'{D.tag(a, k)}_v2_{D.win(w)}'
    A = D.args_e3(w, run)
    odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A); oz = CE.odom_ground_z(A.odom)
    raw, _, _ = CE.load_obstacles(A.run, None)
    pf, _, _ = CE.filter_pred(raw, ign, fr, odom, oz, A)
    B = copy.copy(A); B.range = 1e9; B.min_range = -1.0
    pa, _, _ = CE.filter_pred(raw, ign.iloc[0:0], fr, odom, oz, B)     # height filter only
    cfg = G.EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False)
    grid = G.make_grid(gt, cfg); GG = G.sample_gt(gt, grid, cfg); PF = G.sample_pred(pf, grid, cfg); PA = G.sample_pred(pa, grid, cfg)
    fn_f = fp_f = fn_a = fp_a = ngt = fn_b = fp_b = 0
    fts = np.unique(fr) / 1e9; ibt = {t: g[['x', 'y']].to_numpy(float) for t, g in ign.groupby('t_ns')}
    for tg, gts, p_f, p_a in zip(grid, GG, PF, PA):
        ngt += len(gts)
        m, _ = G._match(gts, p_f, 1.0); fn_f += len(gts) - len(m); fp_f += len(p_f) - len(m)
        m2, _ = G._match(gts, p_a, 1.0); fn_a += len(gts) - len(m2)
        keep = {int(p[0]) for p in p_f}; mp = {j for _, j, _ in m2}
        fp_a += sum(1 for j, p in enumerate(p_a) if j not in mp and int(p[0]) in keep)
        kk = int(np.argmin(np.abs(fts - tg))); ig = ibt.get(int(round(fts[kk] * 1e9)), np.zeros((0, 2)))
        allg = list(gts) + [(-1 - q, x, y, 'ign') for q, (x, y) in enumerate(ig)]
        m3, _ = G._match(allg, p_a, 1.0); ms = {i for i, _, _ in m3 if i < len(gts)}; mpj = {j for _, j, _ in m3}
        fn_b += len(gts) - len(ms)
        fp_b += sum(1 for j, p in enumerate(p_a) if j not in mpj and int(p[0]) in keep)
    return dict(w=w, k=k, gt=ngt, fn_today=fn_f, fp_today=fp_f, fn_variant=fn_a, fp_variant=fp_a, fn_B=fn_b, fp_B=fp_b)
if __name__ == '__main__':
    reps = (1, 2, 3, 4, 6)
    jobs = [('G0', w, k) for w in G.WS for k in reps if (D.N / 'G0' / f'{w}_r{k}').is_dir()]
    with ProcessPoolExecutor(4) as ex: df = pd.DataFrame(list(ex.map(one, jobs)))
    df.to_csv(OUTD + '/evalfilter_variant_g0.csv', index=False)
    s = df.groupby('k')[['gt', 'fn_today', 'fp_today', 'fn_variant', 'fp_variant', 'fn_B', 'fp_B']].sum()
    print(s.to_string()); print('mean per rep', s.mean().round(1).to_dict())
    print('delta (variant - today) per rep: FN', (s.fn_variant - s.fn_today).to_dict(), 'FP', (s.fp_variant - s.fp_today).to_dict())
    print('variant B delta per rep: FN', (s.fn_B - s.fn_today).to_dict(), 'FP', (s.fp_B - s.fp_today).to_dict())
    for v, a, b in [('A', 'fn_variant', 'fp_variant'), ('B', 'fn_B', 'fp_B')]:
        print(f'MOTA gain variant {v} (FN+FP only), per rep:', (100 * ((s.fn_today + s.fp_today) - (s[a] + s[b])) / s['gt']).round(2).to_dict())
    print((df.assign(dA=df.fn_variant - df.fn_today, dB=df.fn_B - df.fn_today, dBfp=df.fp_B - df.fp_today).groupby('w')[['dA', 'dB', 'dBfp']].sum() / len(reps)).round(1).to_string())
