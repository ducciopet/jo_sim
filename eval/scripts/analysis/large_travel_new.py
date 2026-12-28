#!/usr/bin/env python3
"""The boxes that track_disocclusion_large_travel turns dynamic, dev windows: on an annotated agent or on nothing, by track, with size, speed, length of the straight path and how much of it is the box growing
(28/12). rear = travel of the trailing end of the box along the direction of motion over the last second: ~0 when a fixed surface is being revealed, = travel for a rigid mover.
usage (evaluation container): large_travel_new.py <PS2 json dir> <replays dir> <window,...>"""
import json, os, sys
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, WS = sys.argv[1:4]; O = []
for w in WS.split(','):
    c = json.load(open(f'{E}/PS2_{w}.json'))['config']; raw = pd.read_csv(c['gt'], keep_default_na=False); raw = raw[raw['class'] != '']; raw = raw.astype({q: float for q in 'x y l w yaw'.split()}); A = dict(list(raw.groupby('t_ns'))); fk = np.array(sorted(A))
    a, b = (pd.read_csv(f'{D}/{w}/{k}.csv', on_bad_lines='skip', low_memory=False) for k in ('lt', 'b2')); a, b = a[a.matched == 1], b[(b.matched == 1) & (b.status == 'dynamic')]; B = {t: g[['x', 'y']].to_numpy() for t, g in b.groupby('t')}; H = dict(list(a.groupby('id')))
    for r in a[a.status == 'dynamic'].itertuples():
        o = B.get(r.t)
        if o is not None and np.hypot(o[:, 0] - r.x, o[:, 1] - r.y).min() <= .5: continue
        V = A[fk[np.argmin(np.abs(fk - r.t * 1e9))]]; cs, sn = np.cos(V.yaw), np.sin(V.yaw); dx, dy = r.x - V.x, r.y - V.y; m = (np.abs(cs * dx + sn * dy) <= V.l / 2 + .5) & (np.abs(-sn * dx + cs * dy) <= V.w / 2 + .5) | (np.hypot(dx, dy) <= 1)
        h = H[r.id]; h = h[(h.t <= r.t) & (h.t >= r.t - 1.05)]; p, q = h.iloc[0], h.iloc[-1]; d = np.array([q.ox - p.ox, q.oy - p.oy]); n = np.hypot(*d); e = lambda k: max(k.sx, k.sy) / 2
        O.append(dict(w=w, id=r.id, on='agent' if m.any() else 'nothing', cls=V['class'][m].iloc[0] if m.any() else '', L=max(r.sx, r.sy), H=r.sz, v=r.speed, net=n, rear=n - (e(q) - e(p)), fov=r.fov, ld=r.large_travel))
O = pd.DataFrame(O); T = O.groupby(['on', 'w', 'id']).agg(boxes=('L', 'size'), L=('L', 'median'), H=('H', 'median'), v=('v', 'median'), net=('net', 'median'), rear=('rear', 'median'), fov=('fov', 'mean')).reset_index()
print(T.groupby('on').agg(tracks=('id', 'size'), boxes=('boxes', 'sum')).to_string()); print(T.groupby('on')[['boxes', 'L', 'H', 'v', 'net', 'rear']].quantile([.1, .25, .5, .75, .9]).round(2).to_string()); print(O[O.on == 'agent'].groupby('cls').size().to_dict())
for k in ('L > 3', 'v > 4', 'L > 3 and v > 4', 'rear > L'): q = O.query(k); print(k, q.groupby('on').size().to_dict())
