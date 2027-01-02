#!/usr/bin/env python3
"""True route of each start of class_start.py (starts.csv), read from the tracker's own log: depth-leaf / lidar-fallback (projection) / still-object anchor / inherited from another track. Matched by track id and order of the starts; ids whose counts differ are kept apart.
Needs one <dir>/<run>/off.log and off.csv per run. usage: class_routes.py <replay dir>"""
import re, sys; from pathlib import Path; from collections import defaultdict; import pandas as pd, numpy as np
J = Path(__file__).resolve().parents[3]; S = pd.read_csv(J / 'eval/results/dev/class_start_1jan/starts.csv'); X = Path(sys.argv[1]); out = []
P = [(re.compile(r"track #(\d+): first classification 'person' via (\S+)"), None), (re.compile(r"track #(\d+): class 'person' from the still-object anchor"), 'anchor'), (re.compile(r"track #(\d+): inherited class 'person'"), 'inherited')]
for run, q in S.groupby('run'):
    E = defaultdict(list)
    for l in open(X / run / 'off.log', errors='ignore'):
        for p, n in P:
            m = p.search(l)
            if m: E[int(m[1])].append(n or m[2])
    L = pd.read_csv(X / run / 'off.csv', on_bad_lines='skip', low_memory=False, usecols=['t', 'id', 'matched', 'cls']); L = L[L.matched == 1].sort_values(['id', 't'], kind='stable'); c = L.cls.fillna('-').astype(str) == 'person'; s = L[c & ~c.groupby(L.id).shift(fill_value=False)]; T = s.groupby('id').t.apply(list).to_dict()
    for _, r in q.iterrows():
        e, t = E.get(r.id, []), T[r.id]; k = int(np.argmin(np.abs(np.array(t) - r.t))); out.append(e[k] if len(e) == len(t) else '/'.join(sorted(set(e))) + ' (counts differ)' if e else 'not in the log')
    S.loc[q.index, 'true_route'] = out[-len(q):]
S.to_csv(J / 'eval/results/dev/class_start_1jan/starts.csv', index=False); print(S.groupby(['kind', 'true_route']).rows.agg(['size', 'sum']).to_string())
R = pd.read_csv(J / 'eval/results/dev/class_start_1jan/rivals.csv'); R['run'] += '_forelab_moving'; D = R.merge(S[['run', 't', 'id', 'true_route']], on=['run', 't', 'id']); D = D[D.true_route.str.startswith('lidar')]
n = S[S.true_route.str.startswith('lidar')]; print('projection starts', n.groupby('kind').size().to_dict(), 'rebuilt', D.groupby('kind').size().to_dict())
D['rival'] = np.where(D.rivals == 0, 'none', np.where(D.rnear < D.range - .3, 'nearer by 0.3 m or more', 'not nearer')); print(D.groupby(['kind', 'rival']).rows.agg(['size', 'sum']).to_string())
print('height of the person if the YOLO box were at the range of the object'); print(D.groupby('kind').implied.quantile([.05, .1, .25, .5, .75, .9, .95]).unstack().round(2).to_string()); D['tall'] = pd.cut(D.implied, [0, 1.9, 2.1, 2.3, 99], labels=['<1.9', '1.9-2.1', '2.1-2.3', '>2.3']); print(D.groupby(['kind', 'tall'], observed=True).rows.agg(['size', 'sum']).to_string())
