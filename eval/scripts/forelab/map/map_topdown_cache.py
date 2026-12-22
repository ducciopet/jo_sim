#!/usr/bin/env python3
"""fig:map (ForeLab, 22/12): top-view cache of the deployed-rule GLIM maps, same alignment and floor as map_eval (aligned_maps).
Per recording (moving, steady) and variant (none, none2, dynablox, lvdot, v2d, v2dpd):
  <seq>_<var>_ghost : 2D histogram (5 cm) of the map points 0.2-1.8 m above the floor within 0.8 m of any mocap person position
  <seq>_<var>_other : same height band, all other points
  <seq>_<var>_counts: [ghost voxels (10 cm), ghost points] exactly as map_eval (checked against map_<seq>.json)
  <seq>_xedges, <seq>_yedges: grid edges, crop = people's extent + 1.6 m
  <seq>_person_<id>: mocap xy of each helmet track at 2 Hz
usage: map_topdown_cache.py <maps root with <seq>/map_<var>> -> eval/results/forelab/map/map_topdown_cache.npz"""
import json, sys
from pathlib import Path
import numpy as np, pandas as pd
from scipy.spatial import cKDTree
J = Path(__file__).resolve().parents[4]; sys.path[:0] = [str(J / 'eval')]
import map_eval as M  # noqa: E402
root = Path(sys.argv[1]); RES = J / 'eval/results/forelab/map'; out = {}
V = ['none', 'none2', 'dynablox', 'lvdot', 'v2d', 'v2dpd']
for s in ('moving', 'steady'):
    q = f'forelab_{s}'; ref = json.load(open(RES / f'map_{q}.json'))
    maps, info, person, floor = M.aligned_maps(q, [f'{v}={root / q / f"map_{v}"}' for v in V])
    tree = cKDTree(person); lo, hi = person.min(0) - 1.6, person.max(0) + 1.6
    xe, ye = np.arange(lo[0], hi[0] + 0.05, 0.05), np.arange(lo[1], hi[1] + 0.05, 0.05); out[f'{q}_xedges'], out[f'{q}_yedges'] = xe, ye
    for v in V:
        pm = maps.pop(v); band = (pm[:, 2] >= 0.2) & (pm[:, 2] <= 1.8); d, _ = tree.query(pm[:, :2]); g = band & (d <= 0.8)
        gv, gp = len(M.voxels(pm[g], 0.1)), int(g.sum())
        assert (gv, gp) == (ref[v]['ghost_voxels'], ref[v]['ghost_points']), (q, v, gv, gp, ref[v]['ghost_voxels'], ref[v]['ghost_points'])
        out[f'{q}_{v}_ghost'] = np.histogram2d(pm[g, 0], pm[g, 1], [xe, ye])[0].astype(np.int32)
        out[f'{q}_{v}_other'] = np.histogram2d(pm[band & ~g, 0], pm[band & ~g, 1], [xe, ye])[0].astype(np.int32)
        out[f'{q}_{v}_counts'] = np.array([gv, gp]); print(q, v, gv, gp, 'ok', flush=True); del pm
    g = pd.read_csv(J / 'bags/forelab_loq/prepared_calib' / f'{q}_gt.csv'); g = g[g.track_id >= 0]
    for tid, d in g.groupby('track_id'):
        d = d.sort_values('t_ns'); k = np.unique(((d.t_ns - d.t_ns.iloc[0]) // 500_000_000).to_numpy(), return_index=True)[1]
        out[f'{q}_person_{tid}'] = d[['x', 'y']].to_numpy()[k].astype(np.float32)
np.savez_compressed(RES / 'map_topdown_cache.npz', **out)
print('wrote', RES / 'map_topdown_cache.npz', len(out), 'arrays')
