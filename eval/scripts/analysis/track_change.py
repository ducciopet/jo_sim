#!/usr/bin/env python3
"""Why an agent already recognised as moving is static again on its new track (28/12). Input: rows 'yes, another track' of movers_history.py; one case = agent, last right track (donor),
static track now on it (heir). track_inherit_motion_dist acts once, at the birth of the heir, and wants a donor published dynamic, unmatched (or dead for < 0.5 s), within 0.6 m of its
prediction. For each case: the first of these conditions that is false, from the tracker's own csv and lifecycle log.
usage: track_change.py <hist csv.gz> <replays dir with track_debug_lifecycle> <out csv>"""
import re, sys
import numpy as np, pandas as pd
H = pd.read_csv(sys.argv[1], keep_default_na=False, na_values=['']); D = sys.argv[2]; H = H[H.since_ok.notna() & ~H.same.astype(str).eq('True')]; R = []
for w, hw in H.groupby('w'):
    L = pd.read_csv(f'{D}/{w}/b.csv', on_bad_lines='skip', low_memory=False); tk = np.sort(L.t.unique()); T = dict(list(L.groupby('id'))); log = open(f'{D}/{w}/b.log').read()
    inh = {int(a): int(b) for a, b in re.findall(r'#(\d+) inherits the motion state of \w+ #(\d+)', log)}; rev = {int(a) for a in re.findall(r'#(\d+) inherited motion revoked', log)}
    for (i, don, trk), g in hw.groupby(['id', 'don', 'trk']):
        A, B = T[don], T[trk]; b = B.iloc[0]; tb = b.t; last_ok = (g.t - g.since_ok).max(); Ab = A[A.t <= tb + 1e-6]; r = dict(w=w, id=i, cls=g.cls.iloc[0], don=don, trk=trk, rows=len(g), was=g.was.iloc[0], born_after_ok=tb - last_ok)
        M = A[(A.matched == 1) & (A.t <= tb + 1e-6)]; dead = A.t.max() < tb - 1e-6; at = Ab.iloc[-1] if len(Ab) else None
        r['ever_dyn'] = bool((A.status == 'dynamic').any()); r['don_dead_for'] = tb - A.t.max() if dead else 0.
        if at is not None:
            p = np.array([at.x, at.y]); q = Ab.tail(4)
            if dead and len(q) > 1: p = p + (q[['x', 'y']].iloc[-1] - q[['x', 'y']].iloc[0]).to_numpy() / max(q.t.iloc[-1] - q.t.iloc[0], .05) * (tb - at.t)
            r['dist'] = float(np.hypot(*(p - [b.x, b.y]))); r['don_matched'] = int(at.matched) if not dead else 0; r['don_status'] = M.status.iloc[-1] if len(M) else 'none'; r['lost_for'] = tb - M.t.max() if len(M) else np.nan
            if len(M): r['dist_last'] = float(np.hypot(M.ox.iloc[-1] - b.x, M.oy.iloc[-1] - b.y)); r['size_d'] = max(M.sx.iloc[-1], M.sy.iloc[-1]); r['size_h'] = max(b.sx, b.sy)
        r['why'] = 'heir older than donor' if at is None else 'inherited, then revoked' if trk in rev else 'inherited, kept' if trk in inh else 'heir born while donor still on a box' if r['don_matched'] else \
            'donor published still (PD) at its last box' if r['don_status'] != 'dynamic' else 'donor dead for more than 0.5 s' if r['don_dead_for'] > .5 else 'further than 0.6 m' if r['dist'] >= .6 else 'should have inherited'
        r['since_birth'] = float((g.t - tb).median()); r['block'] = g.why.mode()[0]; R.append(r)
A = pd.DataFrame(R); A.to_csv(sys.argv[3], index=False, float_format='%.3f'); print(f'{len(A)} cases, {A.rows.sum()} rows, {A.groupby(["w", "id"]).ngroups} agents')
B = A.groupby('why').agg(cases=('rows', 'size'), rows=('rows', 'sum'), windows=('w', 'nunique'), dist=('dist', 'median'), lost_for=('lost_for', 'median'), dead_for=('don_dead_for', 'median'), born_after_ok=('born_after_ok', 'median')).sort_values('rows', ascending=False)
pd.set_option('display.width', 250); print(B.round(2).to_string()); print(A.groupby(['why', 'was']).rows.sum().unstack(fill_value=0).to_string()); print(A.sort_values('rows', ascending=False).head(45).drop(columns=['ever_dyn']).round(2).to_string(index=False))
