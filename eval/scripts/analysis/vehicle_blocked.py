#!/usr/bin/env python3
"""Moving vehicles with nothing published on them (28/12): the tracks inside the annotated box and what holds each back, from the tracker's csv. Input: vehicle_weight.py *_rows / *_tracks.
usage: vehicle_blocked.py <prefix> <replays dir>"""
import sys
import numpy as np, pandas as pd
P, D = sys.argv[1:3]; R = pd.read_csv(P + '_rows.csv.gz'); T = pd.read_csv(P + '_tracks.csv.gz'); X = R[~R.found & R.moving & (R.boxes == 0)].copy(); X = pd.merge_asof(X.sort_values('t'), T[['w', 'id', 't', 'tracks', 'ids', 'seen']].assign(t2=T.t).sort_values('t'), on='t', by=['w', 'id'], direction='nearest', tolerance=.06); print('rows without a scan', X.t2.isna().sum()); o = []
for w, g in X.groupby('w'):
    L = pd.read_csv(f'{D}/{w}/b.csv', on_bad_lines='skip', low_memory=False); L = L[L.matched == 1]; by = dict(list(L.groupby('t'))); ts = np.array(sorted(by)); born = L.groupby('id').t.min()
    for r in g.itertuples():
        t = ts[np.argmin(np.abs(ts - r.t))]; F = by[t]; q = F[F.id.isin([int(i) for i in str(r.ids).split()] if isinstance(r.ids, str) else [])]
        if q.empty: o.append(dict(w=w, id=r.id, t=r.t, why='no confirmed track on it', n=0, fov=r.fov, seen=r.seen, npts=r.npts)); continue
        b = q.loc[(q.sx * q.sy).idxmax()]
        why = 'slow' if not b.speed_ok else 'birth spot' if not b.left_ok else 'consistency' if not b.cons_ok else 'point veto' if 0 <= b.pm_frac < .5 else 'unsteady' if not b.motion_ev else 'disocclusion' if b.disocc else 'size gate' if not b.size_ok and b.dyn_ticks >= b.confirm_ticks else 'waiting'
        o.append(dict(w=w, id=r.id, t=r.t, why=why, n=len(q), fov=r.fov, seen=r.seen, npts=r.npts, age=t - born[b.id], L=max(b.sx, b.sy), v=b.speed, travel=b.large_travel, moving_tracks=int((q.speed > .5).sum()), cls=b.cls))
A = pd.DataFrame(o); print(len(X), 'rows,', X.groupby(['w', 'id']).ngroups, 'vehicles'); print(A.groupby('why').agg(rows=('n', 'size'), vehicles=('id', lambda x: len(set(zip(A.w[x.index], x)))), tracks=('n', 'median'), two=('n', lambda x: (x > 1).mean()), age=('age', 'median'), L=('L', 'median'), v=('v', 'median'), npts=('npts', 'median'), seen=('seen', 'mean')).sort_values('rows', ascending=False).round(2).to_string())
print('per window', A.groupby('w').size().to_dict()); print('age of the largest track, s: quartiles', A.age.quantile([.25, .5, .75]).round(2).tolist())
B = A[A.why == 'disocclusion']; print('held by the disocclusion check, travel of one body length already proven (large_travel):', B.groupby(B.travel.astype(float)).size().to_dict(), 'vehicles', B[B.travel.astype(float) == 1].groupby(['w', 'id']).ngroups)
