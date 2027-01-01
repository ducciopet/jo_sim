#!/usr/bin/env python3
"""Does 'natural motion' (definition.txt of eval/results/dev/natural_motion_1jan) tell people from nobody? Reads the tracker's own log (track_debug_csv) of ForeLab moving replays.
Dynamic rows of tracks apart by: on a moving person (< 0.5 m), on nobody (> 1 m from every annotated person); with / without a class. usage (evaluation container): natural_motion.py <run name>=<csv> ..."""
import os, sys, runpy; from pathlib import Path; from multiprocessing import Pool; J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]
sys.argv = ['x', 'moving', '/dev/null']; M = runpy.run_path(str(J / 'eval/scripts/forelab/stops_score.py'), run_name='lib'); import numpy as np, pandas as pd
def natural(t, x, y, v, T=2.0):   # per row: 1 natural, 0 not, -1 cannot tell
    out = np.full(len(t), -1)
    for i in range(len(t)):
        j = np.searchsorted(t, t[i] - T - 1e-6); age = t[i] - t[j:i + 1]
        if t[i] - t[0] < T - .15: continue
        q = np.minimum((age / (T / 4)).astype(int), 3); m = []
        for k in (3, 2, 1, 0):
            s = q == k
            if not s.any(): break
            m.append((x[j:i + 1][s].mean(), y[j:i + 1][s].mean(), t[j:i + 1][s].mean()))
        if len(m) < 4: continue
        m = np.array(m); d = m[3, :2] - m[0, :2]; net = np.hypot(*d); el = m[3, 2] - m[0, 2]
        a = np.diff(m[:, :2], axis=0) @ d / max(net, 1e-9)
        out[i] = int((a >= net / 6).all() and net >= max(.5 * v[i], .25) * el)
    return out
def one(z):
    r, p = z; L = pd.read_csv(p, on_bad_lines='skip', low_memory=False); L = L[L.matched == 1].sort_values(['id', 't'], kind='stable')
    L['nat'] = np.concatenate([natural(g.t.values, g.ox.values, g.oy.values, g.speed.values) for _, g in L.groupby('id')]); L = L[(L.confirmed == 1) & (L.status == 'dynamic')]
    f = M['frames'] / 1e9; k = np.clip(np.searchsorted(f, L.t), 1, len(f) - 1); k = np.where(abs(f[k] - L.t) < abs(f[k - 1] - L.t), k, k - 1); L['k'] = k; L = L[abs(f[k] - L.t) < .06]
    L['d'] = [np.hypot(*(M['allp'][M['frames'][j]] - (a, b)).T).min() for j, a, b in zip(L.k, L.x, L.y)]; L['r'] = r
    return L[['r', 'id', 't', 'd', 'cls', 'nat', 'fov', 'speed', 'pm_frac']]
if __name__ == '__main__':
    with Pool(4) as P: D = pd.concat(P.map(one, [a.split('=') for a in A]))
    for who, s in (('on a person (<0.5 m)', D.d < .5), ('on nobody (>1 m)', D.d > 1)):
        for c, q in (('with a class', D.cls != '-'), ('without', D.cls == '-')):
            for w, e in (('point shift ok', ~((D.pm_frac >= 0) & (D.pm_frac < .5))), ('point shift says still', (D.pm_frac >= 0) & (D.pm_frac < .5))):
                n = D.nat[s & q & e]; print(f'{who:22s} {c:13s} {w:23s} dynamic rows {len(n):6d} | natural {(n == 1).mean():.2f}  not {(n == 0).mean():.2f}  cannot tell {(n == -1).mean():.2f}')
