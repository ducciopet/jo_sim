#!/usr/bin/env python3
"""S10 (14/12): ID switches of P (coda_v4slg10, original stereo) vs T (coda_v4slg, time-corrected stereo) on 10_w1..w5, reps 1-2.
Reuses idsw_diag.one (e3 bookkeeping, every switch classified swap/replaced/reacquired, class, FOV, new-track age).
-> eval/results/dev/seq10tc/idsw_{events,runs}.csv, idsw.log"""
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import pandas as pd
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import idsw_diag as D
D.N = Path(D.NR) / 'derived/sins_final/dev/seq10tc'
D.tag = lambda a, k: f'S10{a}' + ('' if k == 1 else f'r{k}')
OUT = Path('eval/results/dev/seq10tc'); ARMS = ['P', 'T']; WS = [f'10_w{i}' for i in range(1, 6)]; K = (1, 2)
if __name__ == '__main__':
    with ProcessPoolExecutor(4) as ex:
        res = list(ex.map(D.one, [(a, w, k) for w in WS for a in ARMS for k in K]))
    runs = pd.DataFrame([r for r, _ in res]); ev = pd.DataFrame([e for _, es in res for e in es])
    ev.to_csv(OUT / 'idsw_events.csv', index=False); runs.to_csv(OUT / 'idsw_runs.csv', index=False)
    L = []; p = lambda s: (L.append(s), print(s)); n = len(K)
    for a in ARMS:
        g = runs[runs.arm == a].groupby('k').sum(numeric_only=True).mean()
        p(f'{a}: IDSW {g.idsw:.1f}  TP {g.tp:.0f}  tracks {g.n_tracks:.0f}  short(<1s) {g.short:.0f}')
    p('per window IDSW mean: ' + '  '.join(f"{w} {runs[(runs.arm=='P')&(runs.w==w)].idsw.mean():.1f}->{runs[(runs.arm=='T')&(runs.w==w)].idsw.mean():.1f}" for w in WS))
    p('by kind x class x fov (mean per rep):')
    p((ev.groupby(['arm', 'kind', 'cls', 'fov']).size() / n).unstack('arm').fillna(0).round(1).to_string())
    p('newborn share (new track < 0.5 s): ' + '  '.join(f"{a} {(ev[ev.arm==a].new_age<0.5).mean():.0%}" for a in ARMS))
    p('swap median old-GT distance: ' + '  '.join(f"{a} {ev[(ev.arm==a)&(ev.kind=='swap')].old_d.median():.2f}" for a in ARMS))
    (OUT / 'idsw.log').write_text('\n'.join(L) + '\n')
