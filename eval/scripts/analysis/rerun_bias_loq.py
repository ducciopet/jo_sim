#!/usr/bin/env python3
"""Are the 23/12 LOQ reruns comparable with the healthy runs of the original PC? For every repeated run: MOTA (e4, merged) and
errors minus the mean of the healthy original reps of the same arm and window, and the distance expected by chance (a healthy
original rep against the other healthy ones). usage: rerun_bias_loq.py"""
import json, sys
from math import comb
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent)); import rescore_e4 as E   # noqa: E402
B = E.R / 'rescore_23dec/joint'; N = 'sins_rerun_deadstereo_23dec'; g = {}
for f in [*B.glob('ablation/*/*/e3/*.json'), *B.glob('unseen_sins/e3/*.json'), *B.glob('old_sins/e3/*.json')]:
    j = json.load(open(f)); m = j['metrics']['merged']; t, w = f.stem.split('_', 1); arm = t.split('r')[0]; ds = 'new' if ('unseen' in str(f) or 'coda_new' in str(f)) else 'old'
    g.setdefault((arm, ds, w), []).append((N in j['config']['run'], 100 * (1 - (m['fp'] + m['fn'] + m['idsw']) / m['num_gt']), m['fp'], m['fn']))
d, base, no = [], [], 0
for k, v in sorted(g.items()):
    h = [x for x in v if not x[0]]; r = [x for x in v if x[0]]
    if not r: 
        base += [h[i][1] - np.mean([y[1] for n, y in enumerate(h) if n != i]) for i in range(len(h))] if len(h) > 1 else []; continue
    if not h: no += 1; print('no healthy original rep', k); continue
    for x in r: d.append([x[i] - np.mean([y[i] for y in h]) for i in (1, 2, 3)]); print(k, 'dMOTA %+.2f dFP %+.0f dFN %+.0f' % tuple(d[-1]), 'healthy reps', len(h))
d = np.array(d); q = d[:, 0]; p = int((q > 0).sum()); n = int((q != 0).sum()); s = min(1, 2 * sum(comb(n, i) for i in range(min(p, n - p) + 1)) / 2 ** n)
rng = np.random.default_rng(0); b = [rng.choice(q, len(q)).mean() for _ in range(20000)]
print(f'n {len(q)} mean dMOTA {q.mean():+.2f} CI [{np.percentile(b, 2.5):+.2f}, {np.percentile(b, 97.5):+.2f}] median {np.median(q):+.2f} |d| median {np.median(abs(q)):.2f}; better {p}/{n} sign p {s:.3f}; dFP {d[:, 1].mean():+.1f} dFN {d[:, 2].mean():+.1f}')
print(f'chance: original rep vs the others, n {len(base)}, |d| median {np.median(np.abs(base)):.2f}, 90th {np.percentile(np.abs(base), 90):.2f}; reruns 90th {np.percentile(abs(q), 90):.2f}')
