#!/usr/bin/env python3
"""Review item 1 follow-up (11/12): D-only state metrics of Dynablox and M-detector on CODa unseen, in the paper's state view
(the e3 config of each window + --state-buffer 0.5; these methods publish D only). Pure re-scoring of existing outputs.
-> eval/results/final_v2/review/state_dbx/<TAG>_<w>.json, then coda_state_table.one() style summary printed."""
import json, subprocess, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import coda_pd_views as C   # noqa: E402
OUT = C.OUT / 'state_dbx'
TAGS = {'Dynablox': ['DBXF', 'DBXF2', 'DBXF3'], 'M-detector': ['MDETF', 'MDETF2', 'MDETF3']}
D = 'dynamic'


def run(job):
    t, w = job
    out = OUT / f'{t}_{w}.json'
    if out.exists(): return 'ok'
    c = json.load(open(C.jpath('e3', t, w)))['config']; c.update(state_buffer=0.5, out=str(out))
    cmd = [sys.executable, str(C.REPO / 'eval/coda_eval.py')]
    for k, v in c.items():
        if v is None or v is False: continue
        v = C.fix(v) if isinstance(v, str) else v
        f = '--' + k.replace('_', '-'); cmd += [f] if v is True else [f, str(v)]
    r = subprocess.run(cmd, capture_output=True, text=True, cwd=C.REPO)
    return f'FAIL {t} {w} {r.stderr[-300:]}' if r.returncode else 'ok'


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(3) as ex:
        for r in ex.map(run, [(t, w) for ts in TAGS.values() for t in ts for w in C.WS]):
            if r != 'ok': print(r)
    res = {}
    for n, ts in TAGS.items():
        R = []
        for t in ts:
            Cf, fpD, nfr = {}, 0, 0
            for w in C.WS:
                m = json.load(open(OUT / f'{t}_{w}.json'))['metrics']['full']
                for g, row in m['confusion'].items():
                    for p, k in row.items(): Cf[(g, p)] = Cf.get((g, p), 0) + k
                fpD += m['fp_by_state'].get(D, 0); nfr += m['num_frames']
            tp = Cf.get((D, D), 0); row = sum(k for (g, _), k in Cf.items() if g == D); col = sum(k for (_, p), k in Cf.items() if p == D)
            pdr = sum(k for (g, _), k in Cf.items() if g == 'potentially_dynamic')
            R.append([100 * tp / col, 100 * tp / row, 200 * tp / (row + col), 100 * (1 - Cf.get(('potentially_dynamic', 'missed'), 0) / pdr),
                      (fpD + Cf.get(('potentially_dynamic', D), 0)) / (nfr / 600)])
        res[n] = dict(zip(['D_P', 'D_R', 'D_F1', 'still_found', 'falseD_min'], np.mean(R, 0).round(1).tolist()))
        print(n, res[n])
    json.dump(res, open(C.OUT / 'coda_state_dbx.json', 'w'), indent=1)
