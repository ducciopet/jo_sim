#!/usr/bin/env python3
"""Does the path of an unclassified track tell people from still things? Recorded tracker output only (one complete ForeLab moving run).
Per track, over its life without a class: ticks called dynamic; net travel = largest distance of the centre (median of 5 ticks) from its median place in the first 5 ticks, in m and in body lengths (longest horizontal side, median);
on a person = within 0.5 m of an annotated person in > 50% of its ticks, on nothing = never within 1 m. Then the 24 stops: what the track nearest the person had shown when it stopped.
usage (evaluation container): travel_of_tracks.py <run> <csv out>"""
import os, sys, runpy; from pathlib import Path; J = Path(__file__).resolve().parents[3]; os.chdir(J); run, out = sys.argv[1:3]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib')
import numpy as np, pandas as pd; from rosbags.highlevel import AnyReader; from harness.ros_io import typestore, stamp_ns
STATE = {'static', 'dynamic', 'potentially_dynamic', 'tracked'}; rows = []; ap = M['allp']; ft = np.array(sorted(ap))
with AnyReader([Path(run)], default_typestore=typestore()) as r:
    for c, _, raw in r.messages([c for c in r.connections if c.topic == '/sins/tracker/tracks']):
        m = r.deserialize(raw, c.msgtype); t = stamp_ns(m.header); k = np.abs(ft - t).argmin(); P = ap[ft[k]] if abs(ft[k] - t) < 6e7 else None
        for d in m.detections:
            p = d.bbox.center.position; z = d.bbox.size; L = [h.hypothesis.class_id for h in d.results]
            rows.append((t, int(d.id.split('_')[-1]), p.x, p.y, z.x, z.y, z.z, L[0], next((x for x in L if x not in STATE), ''), np.nan if P is None else np.hypot(*(P - (p.x, p.y)).T).min()))
D = pd.DataFrame(rows, columns='t id x y l w h state cls d'.split()); med = lambda v: pd.Series(v).rolling(5, 1).median().to_numpy()
def path(q):
    x, y = med(q.x), med(q.y); n = np.hypot(x - np.median(q.x[:5]), y - np.median(q.y[:5])); return np.maximum.accumulate(n)

# second test, one setting: the centre moved in the last 3 s by at least max(3 s x 0.25 m/s = the dynamic bar, one body length), person size, and was called dynamic in at least 3 ticks
def earned(q):
    u = q[: (q.cls != '').to_numpy().argmax()] if (q.cls != '').any() else q; x, y, t = med(u.x), med(u.y), u.t.to_numpy() / 1e9; b = np.maximum(u.l, u.w).rolling(30, 1).median().to_numpy(); h = u.h.rolling(30, 1).median().to_numpy()
    j = np.searchsorted(t, t - 3.0); n = np.hypot(x - x[j], y - y[j]); ok = (n >= np.maximum(.75, b)) & (b < 1.3) & (h > .7) & (h < 2.7); dy = np.cumsum(u.state == 'dynamic').to_numpy()
    return np.flatnonzero(ok & (dy >= 3))[:1], np.flatnonzero(ok)[:1], np.flatnonzero(dy >= 20)[:1], u
R = {}; tot = {a: {b: [0, 0] for b in ('person', 'nothing', 'between')} for a in ('today', 'travel+3dyn', 'travel only')}
for i, q in D.groupby('id'):
    a, b, c, u = earned(q); R[i] = {n: (q.t.iloc[k[0]] if len(k) else None) for n, k in (('today', c), ('travel+3dyn', a), ('travel only', b))}
    for n, k in (('today', c), ('travel+3dyn', a), ('travel only', b)):
        if n != 'today' and len(c) and (not len(k) or c[0] < k[0]): k = c   # added to today's rule, not in its place
        if not len(k): continue
        z = u.iloc[k[0]:]; z = z[(z.state != 'dynamic') & z.d.notna()]
        for w, f in (('person', z.d < .5), ('nothing', z.d > 1), ('between', (z.d >= .5) & (z.d <= 1))): tot[n][w][0] += int(f.sum()); tot[n][w][1] += int(f.any())
print(run.split('/')[-1], '- ticks (tracks) without a class that would be PD, no revocation in view:'); [print(f'  {n:12s}', {w: f'{a} ({b})' for w, (a, b) in v.items()}) for n, v in tot.items()]
o = []
for k, s in enumerate(M['S']):
    n_ = 0; g_ = {'published': 0, 'today': 0, 'travel+3dyn': 0, 'travel only': 0}
    for t in s['ns']:
        if t < s['ns'][0] + 1e9: continue
        g = M['gb'][t]; me = g[g.track_id == s['i']].iloc[0]; q = D[(D.t <= t) & (D.t > t - 1.2e8)]; e = np.hypot(q.x - me.x, q.y - me.y); q = q[e < .5]; n_ += 1
        g_['published'] += bool(((q.state != 'static') | (q.cls != '')).any())
        for n in ('today', 'travel+3dyn', 'travel only'): g_[n] += bool(((q.state != 'static') | (q.cls != '') | q.id.map(lambda i: any(R[i][m] is not None and R[i][m] <= t for m in {'today', n}))).any())
    o.append(dict(stop=k, n=n_, **g_))
o = pd.DataFrame(o); print(o[o.published < .9 * o.n].to_string(index=False)); print('sum', o.sum().to_dict())
