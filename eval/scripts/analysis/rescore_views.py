#!/usr/bin/env python3
"""All views of the paper re-scored on saved outputs with the 23/12 scoring corrections (e4, --ignore-order joint). SRC = rescore_23dec.
  coda2_w3: only the 185 stamps not already in coda2_w2 (65 were scored twice; the 13.6 s without annotations are dropped too)
  coda0_w2: the 'Horse' statue is an ignored region
Every file of SRC/joint is copied unless its window is one of the two (then re-scored). New views, from each set's e3 config:
all360 (--pd-everywhere) and pdprev, all / official testing frames, on every split and every method; state360 = state + --pd-everywhere.
side/: variants kept apart (e3 of coda2_w3 with its gap only removed; coda12_w1 without its 10.1 s gap).
usage: rescore_views.py <src> <dst> [jobs]"""
import json, os, re, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent)); import rescore_e4 as E   # noqa: E402
S, T = Path(sys.argv[1]).resolve() / 'joint', Path(sys.argv[2]).resolve(); E.index(); CW = E.D / 'coda_windows'; jobs = {}
win = lambda c: re.sub(r'^gt(in|out)_', '', Path(c['gt']).name).removesuffix('_gt.csv').removesuffix('.csv')


def corr(c):
    c = dict(c); w = win(c)
    if w == 'coda2_w3': c['exclude_frames_of'] = str(CW / 'coda2_w2_gt.csv')
    if w == 'coda0_w2': c['ignore_class'] = 'Horse'
    return c


def add(c, o): jobs.setdefault(o, c)


for f in sorted(S.rglob('*.json')):
    j = json.load(open(f)); c = j.get('config'); r = f.relative_to(S); o = T / 'joint' / r
    if not c: continue
    if win(c) in ('coda2_w3', 'coda0_w2'): add(corr(c), o)
    elif not o.exists(): o.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(f, o)
new = lambda c, **k: corr({**c, **k}); e3 = {}
for d in ('unseen_sins/e3', 'unseen_base/e3', 'old_sins/e3', 'lvdot_v3/e3', 'old_base', 'old_cpz', 'jrdb_sins/e3', 'jrdb_st/e3', 'jrdb_base', 'forelab/e3', *(f'ablation/{a}/{x}/e3' for a in 'PSLDAMOZT' for x in ('coda', 'coda_new'))):
    base = d.removesuffix('/e3'); coda = not d.startswith(('jrdb', 'forelab', 'ablation'))
    for f in sorted((S / d).glob('*.json')):
        c = json.load(open(f))['config']; assert not c.get('pd_everywhere') and not c.get('pd_prev_observable') and c['frames'] == 'all', f
        for v, k in (('all360', dict(pd_everywhere=True)), ('pdprev', dict(pd_prev_observable=True))):
            for t, fr in (('', 'all'), ('/test', 'testing')) if coda else (('', 'all'),):
                o = T / 'joint' / base / (v + t) / f.name
                if not o.exists() or win(c) in ('coda2_w3', 'coda0_w2'): add(new(c, frames=fr, **k), o)
        if win(c) == 'coda2_w3' and coda: add({**c, 'exclude_frames_of': str(CW / 'coda2_w3_gt.csv')}, T / 'side/coda2_w3_gap_only' / base / f.name)
        if win(c) == 'coda12_w1':
            for v, k in (('e3', {}), ('all360', dict(pd_everywhere=True))): add({**c, **k, 'exclude_frames_of': c['gt']}, T / 'side/coda12_w1_no_gap' / v / base / f.name)
for d in ('unseen_sins/state', 'unseen_base/state', 'unseen_dbxstate', 'lvdot_v3/state', 'jrdb_sins/state', 'forelab/state'):
    for f in sorted((S / d).glob('*.json')): add(new(json.load(open(f))['config'], pd_everywhere=True), T / 'joint' / d.removesuffix('/state') / 'state360' / f.name)


def cmd(c, o):
    x = c.get('exclude_frames_of'); q = E.command({k: v for k, v in c.items() if k != 'exclude_frames_of'}, 'joint', o)
    return q + (['--exclude-frames-of', E.fix(x)] if x else [])


def one(i):
    o, c = i
    if o.exists(): return 0
    o.parent.mkdir(parents=True, exist_ok=True); t = o.with_suffix('.tmp')
    q = subprocess.run(cmd(c, t), capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', CODA_EVAL_CACHE=str(E.J / 'bags/rescore_cache')))
    if q.returncode: print('ERR', o, q.stderr[-300:], flush=True); return 1
    t.rename(o); return 0


print('jobs', len(jobs), flush=True)
with ThreadPoolExecutor(int(sys.argv[3]) if len(sys.argv) > 3 else 8) as ex: print('DONE errors', sum(ex.map(one, jobs.items())))
