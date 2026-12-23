#!/usr/bin/env python3
"""PD F1 on the previously observable view with (S2) and without (arm P) the persistence, 18 CODa windows, 3 reps, both rules
(22/12; ablation_v2_extra.py 'pd_f1'). S2 from rescore_22dec, arm P scored here with the S2 config of the same window."""
import json, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent)); import rescore_e4 as E, make_final_tables as M   # noqa: E402
B = E.R / E.os.environ.get('RESCORE', 'rescore_22dec'); NA = E.D / 'sins_ablation_v2/P'; tag = lambda b, k: b if k == 1 else f'{b}r{k}'
IT = [('coda', w) for w in 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split()] + [('coda_new', w) for w in '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()]
E.index(); s2 = lambda ds: 'unseen_sins' if ds == 'coda_new' else 'old_sins'; out = lambda r, ds, w, k: B / r / f'ablation/P/{ds}/pdprev/{tag("A2P", k)}_{w}.json'


def one(j):
    r, ds, w, k = j; o = out(*j); o.parent.mkdir(parents=True, exist_ok=True)
    if o.exists(): return
    c = json.load(open(B / 'before' / s2(ds) / 'pdprev' / f'{tag("S2", k)}_{w}.json'))['config']; sel = NA / ds / f'{w}_r{k}/selected.json'
    sf = '_rerun' if sel.exists() and json.load(open(sel))['use'] == 'rerun' else ''; c['run'] = str(NA / ds / f'{w}_r{k}{sf}' / f'{tag("A2P", k)}_v2_coda{w if "_" in w else "0_" + w}')
    subprocess.run(E.command(c, r, o), check=True, capture_output=True, env=dict(E.os.environ, OMP_NUM_THREADS='1', CODA_EVAL_CACHE=str(E.J / 'bags/rescore_cache')))


with ThreadPoolExecutor(3) as ex: list(ex.map(one, [(r, ds, w, k) for r in ('before', 'joint') for ds, w in IT for k in (1, 2, 3)]))
res = {}
for r in ('before', 'joint'):
    for n, f in (('S2', lambda ds, w, k: B / r / s2(ds) / 'pdprev' / f'{tag("S2", k)}_{w}.json'), ('P', lambda ds, w, k: out(r, ds, w, k))):
        for sp, it in (('all', IT), ('dev', IT[:9]), ('unseen', IT[9:])):
            v = [M.state_f1([dict(confusion=json.load(open(f(ds, w, k)))['metrics']['full']['confusion']) for ds, w in it])['potentially_dynamic'] for k in (1, 2, 3)]
            res[f'{r} {n} {sp}'] = [float(np.mean(v)), v]; print(r, n, sp, round(np.mean(v), 1), np.round(v, 1))
json.dump(res, open(B / 'persistence_pd_f1.json', 'w'), indent=1)
