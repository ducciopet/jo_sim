#!/usr/bin/env python3
"""Scores of chain_street32_aw.sh (A street_v19pb, B street_v20ti) as in score_street.sh, over the whole recording and, to see how even the difference is, in 6 equal pieces of time (all agents).
Also: where the matched moving boxes stand ALONG the motion of the agent against the reference, which is ~43 ms before the stamp (28/12): B, at the stamp, must be further ahead by speed x time.
usage (evaluation container): street32_score.py <out dir>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
import numpy as np, pandas as pd
sys.path[:0] = ['eval']
from harness.ros_io import load_obstacles
O = sys.argv[1]; P = [x for x in os.environ.get('ARMS', 'street_v19pb street_v20ti').split()]; run = lambda p: f'bags/final_scratch/mdp_runs/{p}_' + os.environ.get('SUF', 'r1')
g = pd.read_csv('bags/mdp/mdp_street_gt.csv'); e = np.linspace(g.t_ns.min(), g.t_ns.max() + 1, 7)
for i in range(6): g[(g.t_ns >= e[i]) & (g.t_ns < e[i + 1])].to_csv(f'/tmp/p{i}.csv', index=False)
def sc(a):
    p, n, f = a; o = f'{O}/{p}{n}.json' if not n.startswith('#') else f'/tmp/{p}{n[1:]}.json'
    r = subprocess.run(['python3', 'eval/coda_eval.py', '--run', run(p), '--gt', f, '--odom', 'bags/mdp/mdp_street_odom', '--range', '15', '--out', o], capture_output=True, text=True); assert r.returncode == 0, r.stderr[-500:]
    return a[:2], json.load(open(o))['metrics']['dynamic_only']
J = [(p, n, f'bags/mdp/mdp_street{n}_gt.csv') for p in P for n in ('', '_vehicle', '_person')] + [(p, f'#{i}', f'/tmp/p{i}.csv') for p in P for i in range(6)]
with ThreadPoolExecutor(6) as X: R = dict(X.map(sc, J))
for n in ('', '_vehicle', '_person') + tuple(f'#{i}' for i in range(6)):
    for p in P:
        d = R[p, n]; print(f"{n or 'all':9s} {p} errors {d['fp']+d['fn']+d['idsw']:6d} MOTA {100*d['mota']:6.1f} recall {100*d['tp']/max(1,d['num_gt']):5.1f} precision {100*d['tp']/max(1,d['tp']+d['fp']):5.1f} tp {d['tp']} fp {d['fp']} fn {d['fn']} idsw {d['idsw']} motp {d['motp']:.3f} hota {100*d['hota']:.1f}")
q = g[g.track_id != -1]; T = {}
for i, x in q.groupby('track_id'):
    x = x.sort_values('t_ns'); T[i] = (x.t_ns.values / 1e9, x.x.values, x.y.values, str(x['class'].iloc[0]))
for p in P:
    ob = load_obstacles(run(p))[0]; ob = ob[ob.l.notna() & (ob.state == 'dynamic')]; t = ob.t_ns.values / 1e9; V = []
    for i, (tt, X, Y, c) in T.items():
        s = (t > tt[0] + .3) & (t < tt[-1] - .3)
        if not s.any(): continue
        z = t[s]; gx, gy = np.interp(z, tt, X), np.interp(z, tt, Y); vx = (np.interp(z + .3, tt, X) - np.interp(z - .3, tt, X)) / .6; vy = (np.interp(z + .3, tt, Y) - np.interp(z - .3, tt, Y)) / .6; sp = np.hypot(vx, vy)
        dx, dy = ob.x.values[s] - gx, ob.y.values[s] - gy; k = (np.hypot(dx, dy) < 1.) & (sp > .7)
        if k.sum() >= 5: a = (dx * vx + dy * vy)[k] / sp[k]; V.append((c, k.sum(), np.median(a), np.median(a / sp[k])))
    V = pd.DataFrame(V, columns='cls rows ahead_m ahead_s'.split()); V['kind'] = np.where(V.cls.isin(['Pedestrian', 'person', 'Person']), 'people', 'others'); print(p, 'agents', len(V), '| ahead of the reference, median over agents:', ', '.join(f'{k} ({len(x)}) {100*x.ahead_m.median():+.1f} cm = {1e3*x.ahead_s.median():+.0f} ms' for k, x in V.groupby('kind')))
