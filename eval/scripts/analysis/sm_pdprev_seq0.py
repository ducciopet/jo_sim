#!/usr/bin/env python3
"""SM (still memory) pdprev seq 0 veto (50.1 -> 41.3): which rows does SM lose vs G0 on w1/w2/w3 (pdprev view)?
G0 = dev/vehmem2 G0 reps 1 2 3, SM = dev/stillmem SM reps 1 2 3 (same pairing as the lab's rq_cmp). Uses vm_diag.one.
-> eval/results/dev/stillmem/pdprev_seq0_lost.csv + printed summary"""
import sys
from pathlib import Path
sys.path[:0] = ['eval', 'eval/scripts/analysis']
import idsw_diag as D, vm_diag as V   # noqa: E402
import pandas as pd   # noqa: E402
from concurrent.futures import ProcessPoolExecutor   # noqa: E402
R = Path(D.NR) / 'derived/sins_final/dev'
_a = D.args_e3
def a2(w, run):
    A = _a(w, run); A.pd_prev_observable = True; return A
D.args_e3 = a2
_f = V.frames
def fr(a, w, k):
    if a == 'VM':
        D.N = R / 'stillmem/coda'; D.tag = lambda aa, kk: 'SM' if kk == 1 else f'SMr{kk}'
        try: return _f('SM', w, k)
        finally: D.N = R / 'vehmem2/coda'; D.tag = lambda aa, kk: aa if kk == 1 else f'{aa}r{kk}'
    D.N = R / 'vehmem2/coda'; return _f(a, w, k)
V.frames = fr
if __name__ == '__main__':
    with ProcessPoolExecutor(4) as ex:
        res = list(ex.map(V.one, [(w, k) for w in ['w1', 'w2', 'w3'] for k in (1, 2, 3)]))
    lost = pd.DataFrame([x for l, _ in res for x in l]); fp = pd.DataFrame([x for _, f in res for x in f])
    print('lost rows per rep'); print((lost.groupby(['w', 'cls', 'moving', 'fov']).size() / 3).round(1).to_string())
    print('top gids'); print((lost.groupby(['w', 'gid', 'cls']).size() / 3).sort_values(ascending=False).head(10).round(1).to_string())
    print('nearest SM box length (lost)'); print(lost.near_len.describe().round(2).to_string()); print('no SM box within 3 m: %.0f%%' % (100 * lost.near_d.isna().mean()))
    print('SM-only FP per rep:', (fp.groupby('w').size() / 3).round(1).to_dict(), 'len>3 m %.0f%%' % (100 * (fp.len > 3).mean()))
    Path('eval/results/dev/stillmem').mkdir(parents=True, exist_ok=True); lost.to_csv('eval/results/dev/stillmem/pdprev_seq0_lost.csv', index=False)
