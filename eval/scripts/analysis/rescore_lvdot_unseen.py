#!/usr/bin/env python3
"""Final CODa / JRDB scores of the paper (user OK 30/12/2026): <src> = scan grid (rescore_30dec_gridscans), <dst> = copy of it in which LV-DOT on the
9 unseen windows is scored from the 30 Hz runs of this PC (baselines_ext/lvdot/coda_v4_loq) instead of the lab PC's (coda_v3); same stored config, only
the run path changes. Prints the publication rate and MOTA of both groups. usage: rescore_lvdot_unseen.py <src> <dst>"""
import json, os, shutil, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent)); import rescore_e4 as E   # noqa: E402
S, T = (Path(x).resolve() / 'joint' for x in sys.argv[1:3]); A, B = (E.D / 'baselines_ext/lvdot' / x for x in ('coda_v3', 'coda_v4_loq'))
W = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(); E.index(); jobs = []; n = 0
for f in sorted(S.rglob('*.json')):
    r = f.relative_to(S); o = T / r; w = f.stem.split('_coda')[-1]; o.parent.mkdir(parents=True, exist_ok=True)
    if r.parts[0] == 'lvdot_v3' and w in W: jobs.append((f, o))
    elif not o.exists(): shutil.copy2(f, o); n += 1


def one(j):
    f, o = j; c = dict(json.load(open(f))['config']); assert Path(c['run']).parent == A and c['grid'] == 'scans', f
    if o.exists(): return
    c['run'] = str(B / Path(c['run']).name); assert Path(c['run']).exists(), c['run']; x = c.pop('exclude_frames_of'); t = o.with_suffix('.tmp')
    if isinstance(c.get('ignore_class'), list): c['ignore_class'], = c['ignore_class']
    q = subprocess.run(E.command(c, 'joint', t) + (['--exclude-frames-of', E.fix(x)] if x else []), capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS='1', CODA_EVAL_CACHE=str(E.J / 'bags/rescore_cache')))
    assert q.returncode == 0, q.stderr[-400:]; t.rename(o)


with ThreadPoolExecutor(10) as ex: list(ex.map(one, jobs))
print('copied', n, 'LV-DOT files scored again', len(jobs))
from rosbags.highlevel import AnyReader   # noqa: E402
def hz(f):
    with AnyReader([f]) as r: return next(c.msgcount for c in r.connections if c.topic.endswith('tracked_bboxes')) / (r.duration / 1e9)
for g, d, R in (('lab PC, coda_v3', A, S), ('LOQ, coda_v4_loq', B, T)):
    h = [[hz(d / f'lvdotF{k}_coda{w}.bag') for k in (1, 2, 3)] for w in W]; print(f'{g}: rate per window {[round(np.mean(x), 1) for x in h]} Hz, single runs {np.min(h):.1f}-{np.max(h):.1f}, mean {np.mean(h):.1f}')
    for v in ('all360', 'pdprev', 'e3'):
        M = [[json.load(open(R / f"lvdot_v3/{v}/LVDOTV3F{'' if k == 1 else k}_coda{w}.json"))['metrics']['merged'] for w in W] for k in (1, 2, 3)]; s = lambda q, k: sum(x[k] for x in q)
        print(f'  {v:7s} MOTA per rep', [round(100 * (1 - (s(q, 'fp') + s(q, 'fn') + s(q, 'idsw')) / s(q, 'num_gt')), 2) for q in M], 'recall', round(np.mean([100 * s(q, 'tp') / s(q, 'num_gt') for q in M]), 1), 'fp', round(np.mean([s(q, 'fp') for q in M])), 'idsw', round(np.mean([s(q, 'idsw') for q in M])))
