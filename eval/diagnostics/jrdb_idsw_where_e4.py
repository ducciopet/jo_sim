#!/usr/bin/env python3
"""JRDB ID switches v1 (SF) vs v2 (S2) finals (30/11, laptop request d): where the extra switches happen.
Re-runs coda_eval's e3 JRDB scoring (--ignore-undefined --range 15 --extra-ignore pano, level full) on the NAS runs, recording the
per-frame matches of harness.metrics, and replays the CLEAR-MOT switch bookkeeping. Per switch: seq, GT state (dynamic/PD),
range to the robot, robot speed, GT within 2 m (crowding), GT in the frame, frames since that GT was last matched (gap vs
direct handover), whether the old track is still alive and matched to another GT (swap), GT D<->PD change within 1 s (stops).
JRDB uses the 360 panorama: every GT is inside a camera FOV, so there is no in/out FOV split. Pure analysis of existing outputs."""
import argparse, json, sys, numpy as np, pandas as pd
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import coda_eval as ce
import harness.metrics as hm
# 22/12 copy of jrdb_idsw_where.py for the e4 rule (--ignore-order joint), SINS v2 only, data on the Kingston; stored = rescore_22dec/joint
NAS = Path('/media/duccio/KINGSTON/datasets_SINS/derived'); IN = NAS / 'final_inputs/jrdb'
SEQ = ['forbes', 'huangb', 'packard2', 'tressider2', 'clark0', 'clark1']
V = {'v2': ('S2', NAS / 'sins_final_v2/jrdb', Path('eval/results/rescore_22dec/joint/jrdb_sins/e3'))}
REC = []
_m = hm._match
def rec(gts, preds, gate):
    m = _m(gts, preds, gate); REC.append((gts, preds, m[0])); return m
hm._match = rec
rows, check = [], []
for v, (tag, nas, res) in V.items():
    for k in (1, 2, 3):
        t = tag if k == 1 else f'{tag}r{k}'
        for s in SEQ:
            J = json.load(open(res / f'{t}_{s}.json')); c = dict(J['config'])
            f = nas / f'{s}_r{k}/selected.json'; rr = f.exists() and json.load(open(f)).get('use') == 'rerun'
            c.update(run=str(nas / f'{s}_r{k}{"_rerun" if rr else ""}/{t}_v2_jrdb_{s}'), gt=str(IN / f'{s}_gt.csv'), odom=str(IN / f'{s}_odom'),
                     extra_ignore=str(IN / f'{s}_pano.csv'))
            a = argparse.Namespace(**c)
            odom = ce.load_odometry(a.odom); gt, ign, frames, _ = ce.build_gt(a.gt, odom, a)
            pred, _, _ = ce.load_obstacles(a.run, a.topic); hm._match = _m; pred, gate, _ = ce.joint_ignore(pred, ign, frames, odom, ce.odom_ground_z(a.odom), a); hm._match = rec
            cfg = hm.EvalConfig(match_dist=a.match_dist, label_mode='full', skip_missing_gt=False, pred_gate_fn=gate)
            grid = hm.make_grid(gt, cfg); REC.clear()
            r = hm.evaluate(gt, pred, cfg).to_dict(); n = r['idsw']
            check.append((v, t, s, n, J['metrics']['full']['idsw']))
            last, lastk = {}, {}
            Gs = [{g[0]: g[3] for g in gts} for gts, _, _ in REC]
            for fi, (gts, preds, m) in enumerate(REC):
                tt = grid[fi]; oi = np.argmin(np.abs(odom[:, 0] - tt)); rx, ry = odom[oi, 1:3]
                sp = np.hypot(*(odom[min(oi + 5, len(odom) - 1), 1:3] - odom[max(oi - 5, 0), 1:3])) / max(1e-3, odom[min(oi + 5, len(odom) - 1), 0] - odom[max(oi - 5, 0), 0])
                P = np.array([[g[1], g[2]] for g in gts]) if gts else np.zeros((0, 2))
                mp = {preds[j][0]: gts[i][0] for i, j, _ in m}
                for i, j, _ in m:
                    gid, pid = gts[i][0], preds[j][0]
                    if gid in last and last[gid] != pid:
                        old = last[gid]; g = gts[i]
                        near = int((np.hypot(P[:, 0] - g[1], P[:, 1] - g[2]) < 2.0).sum() - 1)
                        w = range(max(0, fi - 10), min(len(Gs), fi + 11)); sts = {Gs[q][gid] for q in w if gid in Gs[q]}
                        rows.append(dict(v=v, t=t, seq=s, state=g[3], rng=float(np.hypot(g[1] - rx, g[2] - ry)), robot_v=float(sp),
                                         near2m=near, ngt=len(gts), gap=fi - lastk[gid], old_alive=old in {p[0] for p in preds},
                                         swap=old in mp and mp[old] != gid, stop=len(sts) > 1))
                    last[gid] = pid; lastk[gid] = fi
R = pd.DataFrame(rows); C = pd.DataFrame(check, columns=['v', 't', 'seq', 'replay', 'json'])
print('replay == stored idsw:', bool((C.replay == C.json).all()), '| per version (sum 3 reps):', C.groupby('v')[['replay', 'json']].sum().to_dict())
pr = lambda x: f'{x / 3:.0f}'
def tab(col, bins=None, labels=None):
    X = R.assign(b=pd.cut(R[col], bins, labels=labels, right=False) if bins else R[col])
    T = X.groupby(['b', 'v'], observed=True).size().unstack(fill_value=0) / 3
    print(f'\n-- by {col} (mean per rep)'); print(T.round(0).astype(int).to_string())
    return T
out = {}
for col, b, l in [('seq', None, None), ('state', None, None), ('rng', [0, 5, 10, 15.1], ['0-5', '5-10', '10-15']),
                  ('near2m', [0, 1, 2, 4, 99], ['0', '1', '2-3', '4+']), ('ngt', [0, 10, 20, 40, 999], ['<10', '10-19', '20-39', '40+']),
                  ('gap', [1, 2, 6, 21, 10**9], ['1 (direct)', '2-5', '6-20', '>20']), ('swap', None, None), ('old_alive', None, None),
                  ('stop', None, None), ('robot_v', [0, 0.1, 0.5, 9], ['still <0.1', '0.1-0.5', '>0.5'])]:
    out[col] = tab(col, b, l).to_dict()
R.to_csv('eval/results/rescore_22dec/jrdb_idsw_events_joint.csv.gz', index=False)
json.dump({k: {str(a): {str(b): c for b, c in d.items()} for a, d in t.items()} for k, t in out.items()}, open('eval/results/rescore_22dec/jrdb_idsw_where_joint.json', 'w'), indent=1)
