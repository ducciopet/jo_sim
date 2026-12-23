#!/usr/bin/env python3
"""Review item 5 follow-up (11/12): why does SINS label PD agents that the GT labels moving (CODa unseen, state view)?
Pure analysis of the paper-v2 S2 runs (3 reps). Same GT, filters and 1 m matching as coda_eval's state view (config of the
stored state JSON: --state-buffer 0.5, --ignore-undefined), CLEAR-MOT matching per grid frame as idsw_diag.py.
For every matched pair GT=D, pred=PD: GT speed (centred 1 s difference used by the GT), the SINS track's published class at
that frame (classified = a class in the published row; unclassified = motion-earned PD), and whether that SINS track id was
ever published D before that frame. -> eval/results/final_v2/review/pd_on_moving.{csv,md}"""
import argparse, json, sys
from pathlib import Path
import numpy as np, pandas as pd
REPO = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(REPO / 'eval'), str(REPO / 'eval/scripts/analysis')]
import coda_eval as CE   # noqa: E402
RES = sys.argv[2] if len(sys.argv) > 2 else 'rescore_22dec'; OUTD = sys.argv[3] if len(sys.argv) > 3 else f'eval/results/{RES}'; ORDER = sys.argv[1]   # before (e3) | joint (e4); copy of pd_on_moving.py (22/12), configs from rescore_22dec
WS = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match   # noqa: E402
from harness.tracks import objects   # noqa: E402
D, PD = 'dynamic', 'potentially_dynamic'
rows = []
for k, t in enumerate(['S2', 'S2r2', 'S2r3'], 1):
    for w in WS:
        c = json.load(open(REPO / f'eval/results/{RES}/before/unseen_sins/state/{t}_{w}.json'))['config']
        A = argparse.Namespace(**{kk: v for kk, v in c.items()})
        odom = CE.load_odometry(A.odom); gt, ign, frames, _ = CE.build_gt(A.gt, odom, A)
        pred, _, _ = CE.load_obstacles(A.run, None); gate = None
        if ORDER == 'joint': pred, gate, _ = CE.joint_ignore(pred, ign, frames, odom, CE.odom_ground_z(A.odom), A)
        else: pred, _, _ = CE.filter_pred(pred, ign, frames, odom, CE.odom_ground_z(A.odom), A)
        po = objects(pred).sort_values('t_ns')
        firstD = po[po.state == D].groupby('track_id')['t_ns'].min().to_dict()
        cls = {(int(r.track_id), int(r.t_ns)): (r._asdict().get('_6') if False else getattr(r, 'cls', None)) for r in []}
        pcls = po.set_index(['track_id', 't_ns'])['class'] if 'class' in po else None
        gsp = {i: (g['t_ns'].to_numpy() / 1e9, g['score'].to_numpy()) for i, g in objects(gt).groupby('track_id')}
        cfg = EvalConfig(match_dist=1.0, label_mode='full', skip_missing_gt=False)
        grid = make_grid(gt, cfg); G = sample_gt(gt, grid, cfg); P = sample_pred(pred, grid, cfg)
        ft = np.unique(po['t_ns'].to_numpy())
        for tg, gts, ps in zip(grid, G, P):
            ps = gate(tg, gts, ps) if gate is not None else ps
            m, _ = _match(gts, ps, 1.0)
            for i, j, _ in m:
                if gts[i][3] != D or ps[j][3] != PD: continue
                gid, pid = gts[i][0], int(ps[j][0])
                tt, ss = gsp[gid]; sp = float(ss[np.argmin(np.abs(tt - tg))])
                fi = ft[max(0, np.searchsorted(ft / 1e9, tg, side='right') - 1)]
                cl = None
                if pcls is not None:
                    try: cl = pcls.loc[(pid, fi)]
                    except KeyError: cl = None
                    if isinstance(cl, pd.Series): cl = cl.iloc[0]
                rows.append(dict(rep=k, w=w, t=round(tg - grid[0], 2), gid=gid, pid=pid, gt_speed=round(sp, 3),
                                 classified=bool(cl) and str(cl) not in ('', 'nan', 'None'), cls=cl,
                                 ever_D=pid in firstD and firstD[pid] / 1e9 <= tg))
df = pd.DataFrame(rows); O = REPO / OUTD; df.to_csv(O / f'pd_on_moving_{ORDER}.csv', index=False)
n = len(df) / 3
L = [f'PD predictions on GT-D rows, mean per rep: {n:.0f}']
df['speed_bin'] = pd.cut(df.gt_speed, [0, 0.5, 1.0, 99], labels=['0.3-0.5', '0.5-1.0', '>1.0'])
for key in ('speed_bin', 'classified', 'ever_D'):
    L.append(f'by {key}: ' + ', '.join(f'{a} {v / 3:.0f} ({100 * v / len(df):.0f}%)' for a, v in df[key].value_counts().sort_index().items()))
L.append('classified x ever_D:\n' + (pd.crosstab(df.classified, df.ever_D) / 3).round(0).to_string())
L.append('by class: ' + ', '.join(f'{a} {v / 3:.0f}' for a, v in df['cls'].fillna('none').value_counts().items()))
L.append('distinct GT agents: ' + ', '.join(f'rep{r} {g.gid.nunique()} in {g.w.nunique()} windows' for r, g in df.groupby('rep')))
L.append('rows per window (rep mean): ' + ', '.join(f'{a} {v / 3:.0f}' for a, v in df.w.value_counts().items()))
(O / f'pd_on_moving_{ORDER}.md').write_text('\n'.join(L) + '\n'); print('\n'.join(L))
