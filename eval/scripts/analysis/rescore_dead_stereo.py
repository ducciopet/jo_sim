#!/usr/bin/env python3
"""Paper re-scoring with the dead-stereo runs replaced (23/12/2026, LOQ - SINS).
41 SINS runs behind the paper tables had no stereo cloud in the detector (run_sanity.py check 3b); they were repeated on the
LOQ (chain_dead_stereo_rerun.sh). This script copies <src> (rescore_22dec) to <dst> and re-scores, with the same stored
config and the run path replaced, every JSON whose run is one of the repeated ones. All other files are byte copies.
usage: rescore_dead_stereo.py <src> <dst> [jobs]"""
import json, os, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent)); import rescore_e4 as E   # noqa: E402
S, T = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(); N = E.D / 'sins_rerun_deadstereo_23dec'; new = {}
for p in [*N.glob('final/*/*'), *N.glob('abl/*/*/*')]:
    x = [q for q in p.iterdir() if q.is_dir() and not q.name.endswith('_logs')]; assert len(x) == 1 and x[0].name not in new, p; new[x[0].name] = x[0]
assert len(new) == 40, len(new)
E.index(); jobs = []; hit = {}
for r in ('before', 'joint'):
    for f in sorted((S / r).rglob('*.json')):
        o = T / r / f.relative_to(S / r); o.parent.mkdir(parents=True, exist_ok=True); c = json.load(open(f)).get('config') or {}; n = Path(str(c.get('run') or '')).name
        if n in new: c['run'] = str(new[n]); jobs.append((c, r, o)); hit[n] = hit.get(n, 0) + 1
        elif not o.exists(): shutil.copy2(f, o)
print('runs', len(new), 'with files', len(hit), 'without', sorted(set(new) - set(hit)), 'files to re-score', len(jobs), flush=True)


def one(j):
    c, r, o = j; t = o.with_suffix('.tmp')
    q = subprocess.run(E.command(c, r, t), capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', CODA_EVAL_CACHE=str(E.J / 'bags/rescore_cache')))
    if q.returncode: print('ERR', o, q.stderr[-300:], flush=True); return 1
    assert json.load(open(t))['config']['run'] == c['run']; t.rename(o); return 0


with ThreadPoolExecutor(int(sys.argv[3]) if len(sys.argv) > 3 else 8) as ex: print('DONE errors', sum(ex.map(one, jobs)))
