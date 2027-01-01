#!/usr/bin/env python3
"""Which check of the tracker keeps a WALKING person of ForeLab moving 'static': the tracker's own log (track_debug_csv) of tracker-only replays, not a reconstruction from the outputs.
Person-instants with ground truth dynamic and a confirmed, matched track without a class within 0.5 m; the first check that fails, in the tracker's order (as static_why.py):
  slow, birth spot, consistency, point veto, unsteady (no steady speed and no point vote), disocclusion, size gate, waiting (all passed, ticks < confirm ticks), none = dynamic.
Then the walk of up to 5 s before each missed stop. usage (evaluation container): block_reason.py <replays dir> <run> ..."""
import os, sys, runpy; from pathlib import Path; from collections import Counter; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd; gb, S = M['gb'], M['S']
FOV = {(a, b): str(f) == 'True' for a, b, f in pd.read_csv(M['G'], usecols=['t_ns', 'track_id', 'in_fov'])[['t_ns', 'track_id', 'in_fov']].itertuples(index=False)}
def why(r): return 'dynamic' if r.status == 'dynamic' else 'slow' if not r.speed_ok else 'birth spot' if not r.left_ok else 'consistency' if not r.cons_ok else 'point veto' if 0 <= r.pm_frac < .5 else 'unsteady' if not r.motion_ev else 'disocclusion' if r.disocc else 'size gate' if not r.size_ok and r.dyn_ticks >= r.confirm_ticks else 'waiting'
def one(run):
    L = pd.read_csv(f'{A[0]}/{run}/t.csv', on_bad_lines='skip', low_memory=False); L = L[(L.confirmed == 1) & (L.matched == 1)]; by = dict(tuple(L.groupby('t'))); ts = np.array(sorted(by)); R = []
    for t, g in gb.items():
        k = np.abs(ts - t / 1e9).argmin()
        if abs(ts[k] - t / 1e9) > .06: continue
        T = by[ts[k]]
        for g1 in g.itertuples():
            d = np.hypot(T.x - g1.x, T.y - g1.y)
            if d.min() > .5: R.append((run, t, g1.track_id, g1.state, FOV.get((t, g1.track_id)), 'no track', -1, 0, 0, '')); continue
            r = T.loc[d.idxmin()]; c = isinstance(r.cls, str) and r.cls not in ('', '-'); R.append((run, t, g1.track_id, g1.state, FOV.get((t, g1.track_id)), 'has class' if c else why(r), int(r.id), r.speed, r.pm_frac, r.status))
    return R
if __name__ == '__main__':
    with Pool(3) as P: D = pd.DataFrame(sum(P.map(one, A[1:]), []), columns='run t person state fov why trk speed pm status'.split())
    D.to_csv(f'{A[0]}/blocks.csv', index=False); W = D[(D.state == 'dynamic')]; pd.set_option('display.width', 200)
    print('walking person-instants (% by column: in view False / True)'); x = W.groupby(['why', 'fov']).size().unstack(fill_value=0); print(x.join((100 * x / x.sum()).round(1), rsuffix=' %').to_string())
    for r, q in W[W.fov == False].groupby('run'): print(r, 'out of view', dict((100 * q.why.value_counts(normalize=True)).round(1)))
    print('walk of up to 5 s before the stops, out of 3 replays: first failing check of the track the person has at the stop')
    for k, s in enumerate(S):
        q = D[(D.person == s['i']) & (D.t >= s['ns'][0] - 5e9) & (D.t < s['ns'][0]) & (D.state == 'dynamic')]; print(f'{k:2d} out of view {100 * (q.fov == False).mean():3.0f}% ', dict(q.why.value_counts()))
