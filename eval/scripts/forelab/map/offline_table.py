#!/usr/bin/env python3
"""Pooled table of offline_rejection_forelab_{moving,steady}.json: point and voxel counts summed over the two sequences.
-> eval/results/forelab/map/offline_table.json"""
import json
from pathlib import Path
B = Path(__file__).resolve().parents[4] / 'eval/results/forelab/map'; S = [json.load(open(B / f'offline_rejection_forelab_{s}.json')) for s in ('moving', 'steady')]; out = {}
print(f"{'method':10s} {'rule':8s} person pts removed | near-path removed | static pts kept | ghost vox removed (moving / steady / pooled each)")
for m in S[0]['methods']:
    for r in S[0]['methods'][m]:
        c = [s['methods'][m][r]['counts'] for s in S]; T = lambda k, d: 100 * sum(x[k] for x in c) / sum(s[d] for s in S)
        o = dict(person_points_removed=T('person_removed', 'person_points'), near_path_points_removed=T('near_path_removed', 'near_path_points'), static_points_kept=100 - T('static_removed', 'static_points'), ghost_voxels_removed=100 * (1 - sum(x['ghost_voxels'] for x in c) / sum(x['ghost_voxels_none'] for x in c)),
                 ghost_points_removed=100 * sum(x['person_removed'] + x['near_path_removed'] for x in c) / sum(s['ghost_points'] for s in S))
        out.setdefault(m, {})[r] = o; print(f'{m:10s} {r:8s}', ' | '.join(' / '.join(f"{s['methods'][m][r][k]:5.1f}" for s in S) + f' / {o[k]:5.1f}' for k in ('person_points_removed', 'near_path_points_removed', 'static_points_kept', 'ghost_voxels_removed')))
json.dump(out, open(B / 'offline_table.json', 'w'), indent=1)
