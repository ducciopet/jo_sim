"""Re-score the G0 vehmem2 runs (NAS) with coda_eval in both --ignore-order modes; compare 'before' with the stored e3 JSONs."""
import json, subprocess, sys, os
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
sys.path[:0] = ['eval/scripts/analysis', 'eval']
import idsw_diag as D
D.N = Path(D.NR) / 'derived/sins_final/dev/vehmem2/coda'
OUT = Path(sys.argv[1]); OUT.mkdir(parents=True, exist_ok=True)
E3 = Path('eval/results/dev/vehmem2/coda/G0/e3')
WS = ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']
def one(job):
    w, k, mode = job
    run = D.N / 'G0' / f'{w}_r{k}' / f'{D.tag("G0", k)}_v2_{D.win(w)}'
    A = D.args_e3(w, run)
    o = OUT / mode / f'{D.tag("G0", k)}_{w}.json'
    cmd = [sys.executable, 'eval/coda_eval.py', '--run', str(run), '--gt', A.gt, '--odom', A.odom, '--ignore-undefined',
           '--ignore-order', mode, '--out', str(o)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode: return job, r.stderr[-500:]
    return job, None
jobs = [(w, k, m) for w in WS for k in (1, 2, 3, 4, 6) for m in ('before', 'joint') if (D.N / 'G0' / f'{w}_r{k}').is_dir()]
with ProcessPoolExecutor(4) as ex:
    for job, err in ex.map(one, jobs):
        if err: print('ERR', job, err)
print('jobs', len(jobs))
