#!/usr/bin/env python3
"""Numbers of the ablation text that tables_views.py does not print, for the old (rescore_23dec_final) and the new folder: F1 of D and PD in the
state view (pooled over the 18 windows, mean of 3 reps; *_all also counts unmatched predictions), PD F1 in pdprev, survival of still / moving agents
after an exit (persistence.py, gaps up to 0.5 s), windows and split per arm. The old folder must give the numbers printed in the paper.
usage: frontcal_extra.py <old> <new> <out.json>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = ['eval', 'eval/scripts/analysis', 'eval/analysis', 'eval/diagnostics']
OLD, NEW, OUT = (Path(x).resolve() for x in sys.argv[1:4]); D, PD = 'dynamic', 'potentially_dynamic'
DEV = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); U = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(); c_ = lambda w: f'coda{w}' if w[0] != 'w' else f'coda0_{w}'
def f1(ms):
    C, fp = {}, {}
    for m in ms:
        for k, n in m['fp_by_state'].items(): fp[k] = fp.get(k, 0) + n
        for g, r in m['confusion'].items():
            for p, n in r.items(): C[g, p] = C.get((g, p), 0) + n
    o = {}
    for s, k in ((D, 'D'), (PD, 'PD')):
        tp = C.get((s, s), 0); row = sum(n for (g, _), n in C.items() if g == s); col = sum(n for (_, p), n in C.items() if p == s); o[k] = 200 * tp / (row + col); o[k + '_all'] = 200 * tp / (row + col + fp.get(s, 0))
    return o
def load(R, a, v, w, k):
    ds = 'coda_new' if w in U else 'coda'; t = '' if k == 1 else f'r{k}'; d, n = (f'ablation/{a}/{ds}', 'A2' + a) if a != 'S2' else ('unseen_sins' if w in U else 'old_sins', 'S2')
    for x in (w, c_(w)):
        if (f := R / f'joint/{d}/{v}/{n}{t}_{x}.json').exists(): return json.load(open(f))
    raise FileNotFoundError(f'{R} {d} {v} {n}{t}_{w}')
res = {}
jobs = []
for w in DEV[:8]:
    for a in ('S2', 'P'):
        for k in (1, 2, 3):
            c = load(NEW, a, 'state', w, k)['config']; o = NEW / f'events/persistence_g0.5/{a}/{w}_r{k}.json'; o.parent.mkdir(parents=True, exist_ok=True)
            if not o.exists(): jobs.append([sys.executable, 'eval/scripts/analysis/event_views.py', '--child', 'persistence', '--run', c['run'], '--gt', c['gt'], '--odom', c['odom'], '--gap', '0.5', '--out', str(o)])
def run(q): p = subprocess.run(q, capture_output=True, text=True); assert p.returncode == 0, p.stderr[-500:]
with ThreadPoolExecutor(10) as ex: list(ex.map(run, jobs))
from persistence import summarize   # noqa: E402
for n, R in (('old', OLD), ('new', NEW)):
    r = res[n] = {'F1': {}, 'persistence': {}}
    for a in ('S2', *'SDOAPLM'):
        r['F1'][a] = {f'{v}_{k}': round(float(np.mean([f1([load(R, a, v, w, i)['metrics']['full'] for w in DEV + U])[k] for i in (1, 2, 3)])), 1) for v in ('state', 'pdprev') for k in ('D', 'PD', 'PD_all')}
    for a in ('S2', 'P'):
        ex, idn = [], []
        for w in DEV + U:
            for k in (1, 2, 3):
                f = R / f'events/persistence_g0.5/{a}/{w}_r{k}.json'; f = f if f.exists() else OLD / f'events/persistence_g0.5/{a}/{w}_r{k}.json'; assert n == 'old' or w not in DEV[:8] or f.is_relative_to(NEW); d = json.load(open(f)); ex += [dict(e, w=Path(d['gt']).name) for e in d['exits']]; idn += d['identity']
        s = summarize(ex, idn); g = lambda k, z: s.get(k, {}).get('S', {}).get(z)
        r['persistence'][a] = dict(still_2s=g('persistence_any_still', '2'), still_5s=g('persistence_any_still', '5'), exits=s['persistence_any_still']['n'], still_agents=len({(e['w'], e['gid']) for e in ex if e['mode'] == 'any' and e['still']}), moving_2s=g('persistence_any_moving', '2'), identity_exit=s.get('identity_exit'))
json.dump(res, open(OUT, 'w'), indent=1)
for n in res:
    print('==', n); [print('  F1', a, v) for a, v in res[n]['F1'].items()]; [print('  after exit', a, v) for a, v in res[n]['persistence'].items()]
