#!/usr/bin/env python3
"""Published boxes with class person, by height: how many sit on an annotated person and how many on nothing (28/12, after the 3 m 'persons' among the false still boxes of scantime31). Every published row,
not only the scored ones. On a person = an annotated Pedestrian within 0.8 m of the centre at the same scan; on nothing = no annotated object of any class within 2.5 m.
usage (evaluation container): person_height.py <runs dir> <windows dir> <arm:item=window> ..."""
import sys, glob; from multiprocessing import Pool
import numpy as np, pandas as pd
sys.path[:0] = ['eval']
from harness.ros_io import load_obstacles, load_track_classes
def one(q):
    run, gt = q; p = load_obstacles(run)[0]; p = p[p.l.notna() & (p.state != 'static')].copy(); c = load_track_classes(run); p['cls'] = [c.get((int(t), int(i)), '') for t, i in zip(p.t_ns, p.track_id)]; p = p[p.cls == 'person']; g = pd.read_csv(gt); R = []; tg = np.sort(g.t_ns.unique()); G = dict(list(g[g.track_id != -1].groupby('t_ns')))
    for t, x in p.groupby('t_ns'):
        k = tg[np.argmin(np.abs(tg - t))]
        if abs(k - t) > 3e7: continue
        q = G.get(k)
        for r in x.itertuples():
            d = np.hypot(q.x - r.x, q.y - r.y) if q is not None else pd.Series([99.]); pe = d[(q['class'] == 'Pedestrian')].min() if q is not None and (q['class'] == 'Pedestrian').any() else 99.; R.append((run.split('/')[-1], r.track_id, r.h, r.state, pe < .8, d.min() > 2.5))
    return R
if __name__ == '__main__':
    with Pool(9) as P: A = pd.DataFrame(sum(P.map(one, [tuple(a.split('=')) for a in sys.argv[1:]], chunksize=1), []), columns='run id h state on none'.split())
    A['height'] = pd.cut(A.h, [0, .8, 1.4, 1.9, 2.1, 2.3, 2.5, 2.8, 9]); print(A.groupby('height', observed=False).agg(rows=('h', 'size'), on_a_person=('on', 'sum'), on_nothing=('none', 'sum')).to_string()); print(A[A.state == 'potentially_dynamic'].groupby('height', observed=False).agg(still_rows=('h', 'size'), on_a_person=('on', 'sum'), on_nothing=('none', 'sum')).to_string())
    for H in (2.3, 2.5): z = A[(A.h > H)]; print(f'above {H} m: {len(z)} rows, {z.groupby(["run", "id"]).ngroups} tracks; on a person {int(z.on.sum())} rows of {z[z.on].groupby(["run", "id"]).ngroups} tracks, on nothing {int(z.none.sum())}')
