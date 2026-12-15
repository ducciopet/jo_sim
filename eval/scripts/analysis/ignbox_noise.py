#!/usr/bin/env python3
"""How much of the run-to-run noise of the CODa dev A/Bs comes from predictions on ignored objects outside the 1 m disc?
(15/12, after VM2b: 10_w3 G0 FP 11..273 across identical runs = pieces of a 9.8 m Delivery Truck out of FOV, ignored in e3
as a 1 m disc around its centre.) Re-scores every VM2/VM2b run (e3, merged) with ignore_box False (paper e3) and True
(coda_eval --ignore-box: an ignored object covers its whole box). Evaluation only, no run.
-> eval/results/dev/vehmem2/ignbox/{ignbox_runs.csv,ignbox.log}"""
import sys, os
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np, pandas as pd
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import idsw_diag as D, coda_eval as CE   # noqa: E402
from harness.metrics import EvalConfig, evaluate   # noqa: E402
D.N = Path(D.NR) / 'derived/sins_final/dev/vehmem2/coda'
OUT = Path('eval/results/dev/vehmem2/ignbox')
WS = ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']


def one(job):
    a, w, k = job
    run = D.N / a / f'{w}_r{k}' / f'{D.tag(a, k)}_v2_{D.win(w)}'
    out = []
    for ib in (False, True):
        A = D.args_e3(w, run); A.ignore_box = ib
        odom = CE.load_odometry(A.odom); gt, ign, fr, _ = CE.build_gt(A.gt, odom, A)
        pred, _, _ = CE.load_obstacles(A.run, None); pred, _, _ = CE.filter_pred(pred, ign, fr, odom, CE.odom_ground_z(A.odom), A)
        r = evaluate(gt, pred, EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False))
        out.append(dict(arm=a, w=w, k=k, ignore_box=ib, gt=r.num_gt, fp=r.fp, fn=r.fn, idsw=r.idsw))
    return out


if __name__ == '__main__':
    jobs = [(a, w, k) for a in ('G0', 'VM') for w in WS for k in range(1, 7) if (D.N / a / f'{w}_r{k}' / 'manifest.json').exists()]
    with ProcessPoolExecutor(4) as ex:
        df = pd.DataFrame([x for r in ex.map(one, jobs) for x in r])
    OUT.mkdir(parents=True, exist_ok=True); df.to_csv(OUT / 'ignbox_runs.csv', index=False)
    df['err'] = df.fp + df.fn + df.idsw
    L = []; p = lambda s: (L.append(s), print(s))
    p('# e3 merged errors per run, paper disc (ignore_box False) vs whole ignored box (True)')
    p('\n## per window: std of errors across reps, per arm'); p(df.groupby(['w', 'arm', 'ignore_box']).err.std().unstack().round(1).to_string())
    p('\n## per window: mean FP'); p(df.groupby(['w', 'arm', 'ignore_box']).fp.mean().unstack().round(1).to_string())
    full = df[df.k.isin([1, 2, 3, 4, 6])]
    tot = full.groupby(['arm', 'k', 'ignore_box']).agg(err=('err', 'sum'), ngt=('gt', 'sum')).reset_index()
    tot['mota'] = 100 * (1 - tot.err / tot.ngt)
    p('\n## pooled MOTA per rep (reps 1 2 3 4 6)'); p(tot.pivot_table(index=['arm', 'ignore_box'], columns='k', values='mota').round(2).to_string())
    p('\n## pooled MOTA: mean and std across reps'); p(tot.groupby(['arm', 'ignore_box']).mota.agg(['mean', 'std']).round(2).to_string())
    pr = full.pivot_table(index=['w', 'k', 'ignore_box'], columns='arm', values='err').dropna()
    for ib in (False, True):
        q = pr.xs(ib, level='ignore_box'); p(f'\n## ignore_box={ib}: VM wins {(q.VM < q.G0).sum()}/{len(q)}, losses {(q.VM > q.G0).sum()}')
    (OUT / 'ignbox.log').write_text('\n'.join(L) + '\n')
