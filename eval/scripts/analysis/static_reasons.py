#!/usr/bin/env python3
"""Moving agents seen and tracked but called static (cause 'static' of fn_causes.py, 24/12): the first condition of the dynamic label that fails, RECONSTRUCTED from the published
centre / size / speed as in static_movers.py (the tracker tests the raw detection: close, not exact), and what the tracker calls the same agent in the rest of its life.
  young < 5 published ticks; slow KF speed < 0.25 m/s; net moved < max(0.3, 0.5 x footprint); consist net over 1 s < 0.5 x speed x time; unsteady speed std > 0.5 x mean over 5 ticks;
  size |size - (0.5, 0.5, 1.7)| over (0.8, 0.8, 1.0), all the motion tests passed; other = all pass (debounce, points, disocclusion: not visible)
usage (evaluation container): static_reasons.py <PS2 json dir> <arm dir> <fn_causes csv.gz> <out csv.gz>"""
import json, os, sys
from collections import defaultdict
from multiprocessing import Pool
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, D, IN, OUT = sys.argv[1:5]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
from vehicle_box_live2 import read
from harness.ros_io import stamp_ns
def one(job):
    (w, k), q = job; c = json.load(open(f'{E}/PS2_{w}.json'))['config']; n = os.path.basename(D.rstrip('/')); d = f'{D}/{w}_r{k}'; s = d + '/selected.json'; d += '_rerun' if os.path.exists(s) and json.load(open(s))['use'] == 'rerun' else ''; run = f"{d}/{n if k == 1 else f'{n}r{k}'}_v2_coda{w if '_' in w else '0_' + w}"
    g = pd.read_csv(c['gt'], keep_default_na=False); t0 = g.t_ns.min() / 1e9; g = g[g['class'] != '']; G = {int(i): v.sort_values('t_ns')[['t_ns', 'x', 'y', 'l', 'w', 'h']].astype(float).to_numpy() for i, v in g.groupby('track_id')}; H = defaultdict(list); F = {}
    for m in read(run, '/sins/tracker/tracks'):
        t = stamp_ns(m.header) / 1e9; F[t] = []
        for b in m.detections: p, z = b.bbox.center.position, b.bbox.size; H[b.id].append((t, p.x, p.y, max(z.x, z.y), min(z.x, z.y), z.z, float(b.results[0].hypothesis.score), b.results[0].hypothesis.class_id, len(b.results) > 1)); F[t].append((b.id, len(H[b.id]) - 1))
    ts = np.array(sorted(F)); out = []
    for a in q.itertuples():
        tt = t0 + a.t; f = F[ts[max(np.searchsorted(ts, tt + 1e-6, side='right') - 1, 0)]]; gg = G[a.id]; gt = gg[:, 0] / 1e9; gx, gy = np.interp(tt, gt, gg[:, 1]), np.interp(tt, gt, gg[:, 2]); f = [z for z in f if H[z[0]][z[1]][7] == 'static']
        if not f: continue
        i, n = min(f, key=lambda z: np.hypot(H[z[0]][z[1]][1] - gx, H[z[0]][z[1]][2] - gy)); h = H[i]; e = h[n]; w1 = [z for z in h[:n + 1] if z[0] >= e[0] - 1]; el = e[0] - w1[0][0]; net, n1 = np.hypot(e[1] - h[0][1], e[2] - h[0][2]), np.hypot(e[1] - w1[0][1], e[2] - w1[0][2]); sp = np.array([z[6] for z in h[max(0, n - 4):n + 1]]); v = np.hypot(np.interp(tt + .5, gt, gg[:, 1]) - np.interp(tt - .5, gt, gg[:, 1]), np.interp(tt + .5, gt, gg[:, 2]) - np.interp(tt - .5, gt, gg[:, 2]))
        mot = 'young' if n < 5 else 'slow' if e[6] < .25 else 'net' if net < max(.3, .5 * e[3]) else 'consist' if el < .5 or n1 < .5 * e[6] * el else 'unsteady' if sp.std() > .5 * sp.mean() else ''; big = abs(e[3] - .5) >= .8 or abs(e[4] - .5) >= .8 or abs(e[5] - 1.7) >= 1.
        out.append(dict(w=w, k=k, t=a.t, id=a.id, cls=a.cls, view=a.fov, npts=a.npts, rng=a.rng, trk=i, ticks=n, gt_speed=v, kf=e[6], L=e[3], W=e[4], h=e[5], net=net, why=mot or ('size' if big else 'other'), big=big, bigdim=('L' if abs(e[3] - .5) >= .8 else '') + ('W' if abs(e[4] - .5) >= .8 else '') + ('h' if abs(e[5] - 1.7) >= 1. else ''), gl=gg[0, 3], gh=gg[0, 5], ever=any(z[7] == 'dynamic' for z in h), dist=np.hypot(e[1] - gx, e[2] - gy)))
    return out
if __name__ == '__main__':
    pd.set_option('display.width', 220); Q = pd.read_csv(IN, keep_default_na=False); Q['fov'] = Q.fov.astype(str) == 'True'; Q['npts'] = pd.to_numeric(Q.npts); Q['rng'] = pd.to_numeric(Q.rng, errors='coerce'); Q = Q[(Q.state == 'dynamic') & (Q.cause == 'static')]; K = Q.k.nunique()
    with Pool(12) as P: A = pd.DataFrame(sum(P.map(one, list(Q.groupby(['w', 'k'])), chunksize=1), []))
    A.to_csv(OUT, index=False, float_format='%.3f'); A['who'] = A.cls.map({'Pedestrian': 'pedestrian', 'Bike': 'bike/scooter', 'Scooter': 'bike/scooter'}).fillna('vehicle/other'); O = A[~A['view']]; r = lambda x: (x / K).round(0)
    print(f'called static, moving: {len(A) / K:.0f} per rep, out of view {len(O) / K:.0f} (rows below: out of view, per rep)'); print(r(O.groupby(['why', 'who']).size().unstack(fill_value=0)).assign(all=lambda d: d.sum(axis=1)).to_string())
    print('\nsize over the gate too (share of the rows of each reason)', O.groupby('why').big.mean().round(2).to_dict()); print('dimension over the gate, reason size', r(O[O.why == 'size'].groupby(['who', 'bigdim']).size().unstack(fill_value=0)).to_string())
    print('\nmedians'); print(O.groupby(['why', 'who'])[['gt_speed', 'kf', 'L', 'W', 'h', 'net', 'ticks', 'npts', 'rng', 'dist']].median().round(2).to_string()); print('\nthe same track is dynamic at some time', O.groupby('why').ever.mean().round(2).to_dict())
    n = O.groupby(['why', 'w', 'id']).size().reset_index(name='n'); print('\nagents per reason', n.groupby('why').size().to_dict(), '; the 5 worst hold', {q: round(z.n.nlargest(5).sum() / z.n.sum(), 2) for q, z in n.groupby('why')})
