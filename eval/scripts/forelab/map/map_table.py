#!/usr/bin/env python3
"""tab:res-map (ForeLab, 22/12): ghost voxels / ghost points removed with respect to the map without removal, static kept.
Per sequence and pooled (counts summed over the 2 sequences; static kept weighted by the static voxels of 'none').
none2 = second run without removal = GLIM run-to-run noise (caption). -> eval/results/forelab/map/map_table.json"""
import json
from pathlib import Path
B = Path(__file__).resolve().parents[4] / 'eval/results/forelab/map'; S = ['forelab_moving', 'forelab_steady']
D = {s: json.load(open(B / f'map_{s}.json')) for s in S if (B / f'map_{s}.json').exists()}; out = {}
for n in ('none2', 'dynablox', 'lvdot', 'v2d', 'v2dpd'):
    r = {}
    for k, ss in [(s, [s]) for s in D] + [('pooled', list(D))]:
        red = lambda q: 100 * (1 - sum(D[s][n][q] for s in ss) / sum(D[s]['none'][q] for s in ss)); w = [D[s]['none']['static_voxels'] for s in ss]
        r[k] = dict(ghost_voxels_removed=red('ghost_voxels'), ghost_points_removed=red('ghost_points'), static_kept=100 * sum(a * D[s][n]['static_kept'] for a, s in zip(w, ss)) / sum(w))
        print(f"{n:9s} {k:15s} ghost voxels removed {r[k]['ghost_voxels_removed']:6.1f}%  ghost points removed {r[k]['ghost_points_removed']:6.1f}%  static kept {r[k]['static_kept']:5.1f}%")
    out[n] = r
json.dump(out, open(B / 'map_table.json', 'w'), indent=1)
