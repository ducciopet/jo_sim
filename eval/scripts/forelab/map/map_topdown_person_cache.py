#!/usr/bin/env python3
"""fig:map (ForeLab, 29/12): the top-view cache of map_topdown_cache.py split into points of people and everything else.
Points = the DEPLOYED maps themselves (map_<var>, /glim_ros/aligned_points scan by scan), not the simulated 'glim' rule. Same grid
edges, alignment, floor and 0.2-1.8 m band as map_topdown_cache.npz (edges read from it, map_eval.aligned_maps called the same way).
Person point = offline_rejection.py: within 0.5 m (xy) of a mocap position at the time of the point's scan (nearest GT stamp, <= 0.1 s).
  <seq>_<var>_person        : 2D histogram (5 cm) of the person points
  <seq>_<var>_rest          : all the other points of the band (ghost region and outside together)
  <seq>_<var>_person_counts : [person points in this map, person points in the map without removal]
Checks: person + rest == ghost + other of the old cache, cell by cell (assert); person points left against the simulation (printed, json).
usage: map_topdown_person_cache.py <maps root with <seq>/map_<var>> -> eval/results/forelab/map/map_topdown_person_cache.{npz,json}"""
import json, sys
from pathlib import Path
import numpy as np, pandas as pd
from rosbags.highlevel import AnyReader
from scipy.spatial import cKDTree
J = Path(__file__).resolve().parents[4]; sys.path[:0] = [str(J / 'eval')]
import map_eval as M  # noqa: E402
root = Path(sys.argv[1]); RES = J / 'eval/results/forelab/map'; old = np.load(RES / 'map_topdown_cache.npz'); out, chk = {}, {}
SIM = {'dynablox': 'Dynablox', 'lvdot': 'LV-DOT', 'v2d': 'SINS D', 'v2dpd': 'SINS D+PD'}


def scans(bag):
    """stamp and number of points of every scan, in the order of map_eval.load_run"""
    st, n = [], []
    with AnyReader([bag]) as r:
        for c, t, raw in r.messages([c for c in r.connections if c.topic == '/glim_ros/aligned_points']):
            m = r.deserialize(raw, c.msgtype); st.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9); n.append(len(M.xyz_of(m)))
    return np.array(st), np.cumsum([0] + n)


for s in ('steady', 'moving'):
    q = f'forelab_{s}'; sim = json.load(open(RES / f'offline_rejection_{q}.json')); floor = None; ref = None
    g = pd.read_csv(J / 'bags/forelab_loq/prepared_calib' / f'{q}_gt.csv'); g = g[g.track_id >= 0]
    ts = np.array(sorted(g.t_ns.unique())); at = {t: cKDTree(x[['x', 'y']].to_numpy()) for t, x in g.groupby('t_ns')}
    xe, ye = old[f'{q}_xedges'], old[f'{q}_yedges']; out[f'{q}_xedges'], out[f'{q}_yedges'] = xe, ye
    H = lambda p: np.histogram2d(p[:, 0], p[:, 1], [xe, ye])[0].astype(np.int32)
    for v in ('none', 'dynablox', 'lvdot', 'v2d', 'v2dpd'):
        bag = root / q / f'map_{v}'; maps, _, _, floor = M.aligned_maps(q, [f'{v}={bag}'], floor=floor); pm = maps.pop(v)   # 'none' first: its floor for all
        stamp, off = scans(bag); assert off[-1] == len(pm), (q, v, off[-1], len(pm)); per = np.zeros(len(pm), bool); nogt = 0
        for k, t in enumerate(stamp):
            j = ts[np.argmin(abs(ts - t * 1e9))]
            if abs(j * 1e-9 - t) > 0.1: nogt += 1; continue
            if off[k + 1] > off[k]: per[off[k]:off[k + 1]] = at[j].query(pm[off[k]:off[k + 1], :2])[0] <= 0.5
        band = (pm[:, 2] >= 0.2) & (pm[:, 2] <= 1.8); per &= band; n = int(per.sum()); ref = n if v == 'none' else ref
        a, b = H(pm[per]), H(pm[band & ~per]); d = np.abs(a.astype(int) + b - old[f'{q}_{v}_ghost'] - old[f'{q}_{v}_other'])
        assert d.max() == 0, (q, v, 'cells', int((d > 0).sum()), 'points', int(d.sum()))
        out[f'{q}_{v}_person'], out[f'{q}_{v}_rest'], out[f'{q}_{v}_person_counts'] = a, b, np.array([n, ref])
        left = sim['person_points'] - (sim['methods'][SIM[v]]['glim']['counts']['person_removed'] if v in SIM else 0)
        chk[f'{q}_{v}'] = dict(scans=len(stamp), scans_without_gt=nogt, person_points=n, person_points_none=ref, person_removed_pct=100 * (1 - n / ref), person_points_in_grid=int(a.sum()), rest_points_in_grid=int(b.sum()),
                               simulated_glim_person_points=left, simulated_person_removed_pct=100 * (1 - left / sim['person_points']), cells_different_from_old_cache=0)
        print(q, v, chk[f'{q}_{v}'], flush=True); del pm, per, band
np.savez_compressed(RES / 'map_topdown_person_cache.npz', **out); json.dump(chk, open(RES / 'map_topdown_person_cache.json', 'w'), indent=1)
print('wrote', len(out), 'arrays')
