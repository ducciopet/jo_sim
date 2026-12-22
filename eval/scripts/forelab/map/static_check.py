#!/usr/bin/env python3
"""ForeLab maps (22/12): where are the static voxels a map has and 'none' has not? Same region as map_eval 'static' (> 1.5 m from
every person position, > 0.1 m above the floor, 0.1 m voxels). Distance of each extra voxel (centre) to the nearest static voxel of
'none'; points in the extra voxels; and the width of the floor (std of z within +-0.1 m of the floor, far region).
usage: static_check.py <forelab_seq> <map>=<bag> ... (first = none) -> eval/results/forelab/map/static_check_<seq>.json"""
import json, sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
J = Path(__file__).resolve().parents[4]; sys.path[:0] = [str(J / 'eval')]
import map_eval as M   # noqa: E402
seq = sys.argv[1]; out = {}; ref = None; floor = None
for spec in sys.argv[2:]:
    n = spec.split('=')[0]; m, i, p, fl = M.aligned_maps(seq, [spec], n, floor=floor); floor = fl if floor is None else floor; X = m[n]
    d, _ = cKDTree(p).query(X[:, :2], workers=3); far = X[d > 1.5]; fz = far[np.abs(far[:, 2]) < 0.1, 2]
    v, c = np.unique(np.floor(far[far[:, 2] > 0.1] / 0.1).astype(np.int64), axis=0, return_counts=True); S = set(map(tuple, v))
    if ref is None: ref, tree = S, cKDTree((v + 0.5) * 0.1)
    e = np.array([tuple(x) not in ref for x in v]); q = tree.query((v[e] + 0.5) * 0.1)[0] if e.any() else np.zeros(0)
    out[n] = dict(static_voxels=len(v), extra=int(e.sum()), lost=len(ref - S), extra_within_1_voxel_of_none=float((q <= 0.18).mean()) if len(q) else None, extra_beyond_0p3m=int((q > 0.3).sum()),
                  points_share_in_extra=float(c[e].sum() / c.sum()), extra_median_points=float(np.median(c[e])) if e.any() else None, floor_std_m=float(fz.std()), static_points=int(c.sum()), align_p95_m=i[n]['align_spread_m'])
    print(n, {k: (round(x, 4) if isinstance(x, float) else x) for k, x in out[n].items()}, flush=True)
json.dump(out, open(J / f'eval/results/forelab/map/static_check_{seq}.json', 'w'), indent=1)
