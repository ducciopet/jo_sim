#!/usr/bin/env python3
"""Ablation (tab:supp-ablation) re-scored under both rules (22/12), same commands as rescore_e4.py: the stored config of the
full SINS (final_v2/<ds>/<view>/S2.._<w>.json) with the run replaced by the arm's (rerun chosen by selected.json, as
ablation_v2_score.py). Then the statistics of ablation_v2_score.py / _extra.py (claims() copied by import of its source).
'before' is checked per window against the stored ablation_v2_summary.json. usage: rescore_e4_ablation.py <rescore dir>"""
import json, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent)); import rescore_e4 as E, make_final_tables as M   # noqa: E402
B = Path(sys.argv[1]).resolve(); NA = E.D / 'sins_ablation_v2'; F = E.R / 'final_v2'; src = open(NA / 'scores/ablation_v2_score.py').read()
ns = {}; exec('import itertools, numpy as np\nfrom math import comb\n' + src[src.index('def claims('):src.index('def coda_err(')], ns); claims = ns['claims']
DEV = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); NEW = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
ALL = [('coda', w) for w in DEV] + [('coda_new', w) for w in NEW]; ZT = [('coda', w) for w in DEV[:8]]; tag = lambda b, k: b if k == 1 else f'{b}r{k}'
items = lambda a: ZT if a in 'ZT' else ALL
E.index()


def one(j):
    a, ds, w, k, v, rule = j; o = B / rule / 'ablation' / a / ds / v / f'{tag("A2" + a, k)}_{w}.json'
    if o.exists(): return
    s = NA / a / ds / f'{w}_r{k}' / 'selected.json'; sf = '_rerun' if s.exists() and json.load(open(s))['use'] == 'rerun' else ''
    c = json.load(open(F / ds / v / f'{tag("S2", k)}_{w}.json'))['config']; win = f'coda{w}' if '_' in w else f'coda0_{w}'
    c['run'] = str(NA / a / ds / f'{w}_r{k}{sf}' / f'{tag("A2" + a, k)}_v2_{win}'); o.parent.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(E.command(c, rule, o), capture_output=True, text=True, env=dict(E.os.environ, OMP_NUM_THREADS='1', CODA_EVAL_CACHE=str(E.J / 'bags/rescore_cache')))
    if r.returncode: print('ERR', j, r.stderr[-300:], flush=True)


jobs = [(a, ds, w, k, v, r) for a in 'PSLDAMOZT' for ds, w in items(a) for k in (1, 2, 3) for v in ('e3', 'state') for r in ('before', 'joint')]
with ThreadPoolExecutor(int(sys.argv[2]) if len(sys.argv) > 2 else 8) as ex: list(ex.map(one, jobs))
old = json.load(open(F / 'ablation/ablation_v2_summary.json'))['arms']; oldx = json.load(open(F / 'ablation/ablation_v2_extra.json')); res = {}
s2d = lambda ds: 'unseen_sins' if ds == 'coda_new' else 'old_sins'
get = lambda rule, a, ds, w, k, v: json.load(open(B / rule / (f'{s2d(ds)}/{v}/{tag("S2", k)}_{w}.json' if a == 'S2' else f'ablation/{a}/{ds}/{v}/{tag("A2" + a, k)}_{w}.json')))['metrics']
err = lambda rule, a, it: np.array([[sum(get(rule, a, ds, w, k, 'e3')['merged'][x] for x in ('fp', 'fn', 'idsw')) for ds, w in it] for k in (1, 2, 3)], float)


def extra(rule, a, it):
    f, fm = [], []
    for k in (1, 2, 3):
        f.append(M.state_f1([dict(confusion=get(rule, a, ds, w, k, 'state')['full']['confusion']) for ds, w in it])); ms = [get(rule, a, ds, w, k, 'e3')['merged'] for ds, w in it]
        fm.append(sum(m['fp'] for m in ms) / (sum(m['num_frames'] for m in ms) / 600))
    return dict(f1d=float(np.mean([x['dynamic'] for x in f])), f1pd=float(np.mean([x['potentially_dynamic'] for x in f])), false_min=float(np.mean(fm)))


for rule in ('before', 'joint'):
    print(f'\n== ablation {rule}: arm split MOTA(arm) MOTA(S2) diff CI wins p | F1 D, F1 PD, false/min')
    print('   S2 all', extra(rule, 'S2', ALL))
    for a in 'PSLDAMOZT':
        for sp, it in ((('zt', ZT),) if a in 'ZT' else (('coda_dev', ALL[:9]), ('coda_unseen', ALL[9:]), ('coda_all', ALL))):
            gt = np.array([get(rule, 'S2', ds, w, 1, 'e3')['merged']['num_gt'] for ds, w in it], float); c = claims(err(rule, a, it).mean(0), err(rule, 'S2', it).mean(0), gt, it)
            c.update(extra(rule, a, it)); res.setdefault(rule, {}).setdefault(a, {})[sp] = c; o = old[a].get('coda_seq0_10' if sp == 'zt' else sp)
            chk = f"stored {o['arm']:.3f} {o['diff']:+.3f} {'SAME' if abs(o['arm'] - c['arm']) < 1e-6 and abs(o['diff'] - c['diff']) < 1e-6 else 'DIFFERENT'}" if rule == 'before' else ''
            ci = c['ci95']; print(f"   {a} {sp:11s} {c['arm']:.1f} {c['s2']:.1f} {c['diff']:+.1f} {[round(x, 1) for x in ci] if ci else '-'} {c['arm_better_windows']}/{c['nonzero_windows']} p {c['p_sign']:.3f} {c['p_perm']:.3f} | {c['f1d']:.1f} {c['f1pd']:.1f} {c['false_min']:.0f} | {c['verdict']} {chk}")
json.dump(res, open(B / 'ablation_e3_e4.json', 'w'), indent=1)
