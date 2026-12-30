#!/usr/bin/env python3
"""Size of the grid fault of coda_eval on the paper's scores (30/12/2026; measurement only, no paper number changes).
fixed = 10 Hz from the first annotated scan (every published number); scans = the annotated scans themselves (--grid scans).
SRC = rescore_30dec_frontcal (not touched). Every stored CODa / JRDB JSON of SRC/joint is scored again with its own stored config + --grid;
ForeLab (mocap ground truth, no scan annotations) is copied, so that tables_views.py runs on DST as it is.
usage: rescore_grid.py <src> <dst> [jobs] [--grid fixed|scans] [--match REGEX] [--every N] [--compare]
--compare: also count the files whose merged / full / dynamic_only metrics differ from SRC (with --grid fixed: must be 0)."""
import argparse, json, os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent)); import rescore_e4 as E   # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument('src', type=Path); ap.add_argument('dst', type=Path); ap.add_argument('jobs', nargs='?', type=int, default=10)
ap.add_argument('--grid', default='scans'); ap.add_argument('--match', default='.'); ap.add_argument('--every', type=int, default=1); ap.add_argument('--compare', action='store_true'); a = ap.parse_args()
S, T = a.src.resolve() / 'joint', a.dst.resolve() / 'joint'; assert S.parent != T.parent; E.index(); jobs = []; copied = 0
for f in [x for x in sorted(S.rglob('*.json')) if re.search(a.match, str(x.relative_to(S)))][::a.every]:
    r = f.relative_to(S); o = T / r; o.parent.mkdir(parents=True, exist_ok=True)
    if r.parts[0] == 'forelab':
        copied += 1
        if not o.exists(): shutil.copy2(f, o)
        continue
    c = dict(json.load(open(f))['config']); c.pop('grid', None)
    if isinstance(c.get('ignore_class'), list): c['ignore_class'], = c['ignore_class']
    jobs.append((f, o, c))


def one(j):
    f, o, c = j
    if not o.exists():
        t = o.with_suffix('.tmp'); x = c.get('exclude_frames_of')
        q = E.command({k: v for k, v in c.items() if k != 'exclude_frames_of'}, 'joint', t) + (['--exclude-frames-of', E.fix(x)] if x else []) + ['--grid', a.grid]
        p = subprocess.run(q, capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', CODA_EVAL_CACHE=str(E.J / 'bags/rescore_cache')))
        if p.returncode: print('ERR', o, p.stderr[-300:], flush=True); return 'err'
        t.rename(o)
    if a.compare:
        d = E.differs(json.load(open(f))['metrics'], json.load(open(o))['metrics'])
        if d: print('DIFF', f.relative_to(S), d[:4], flush=True); return 'diff'
    return 'ok'


print('jobs', len(jobs), 'copied', copied, flush=True); n = {}
with ThreadPoolExecutor(a.jobs) as ex:
    for i, r in enumerate(ex.map(one, jobs)):
        n[r] = n.get(r, 0) + 1
        if i % 250 == 249: print(i + 1, n, flush=True)
print('DONE', n)
