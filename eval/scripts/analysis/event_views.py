#!/usr/bin/env python3
"""Velocity, per class, persistence / identity, loss causes and pd_on_moving with the scoring corrections of rescore_views.py.
All of them iterate over annotated GT stamps (or count matched GT rows only), so stretches without annotations add nothing: the
gaps of coda2_w3 and coda12_w1 do not matter here. What changes: the 65 stamps of coda2_w3 shared with coda2_w2 are dropped (after
the GT speeds are computed on the whole track) and the Horse statue of coda0_w2 is ignored. Unchanged code, coda_eval.build_gt wrapped.
SINS_DATA must hold the 23/12 reruns in sins_final_v2 (overlay). usage: event_views.py <out> <overlay derived dir>
also: SINS_DATA=<overlay> event_views.py --child velocity_coda_e4 --splits new dev 1112 --skip M-detector LV-DOT --ignore-order joint --out <out>/velocity
      event_views.py --child pd_on_moving_e4 joint rescore_23dec <out>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = ['eval', 'eval/scripts/analysis', 'eval/analysis', 'eval/diagnostics']
import coda_eval as ce   # noqa: E402
orig = ce.build_gt


def build_gt(gt_csv, odom, a):
    n = Path(gt_csv).name
    if n == 'coda0_w2_gt.csv': a.ignore_class = ['Horse']
    gt, ign, frames, st = orig(gt_csv, odom, a)
    if n == 'coda2_w3_gt.csv': gt = gt[~gt['t_ns'].isin(set(pd.read_csv(Path(gt_csv).with_name('coda2_w2_gt.csv'), usecols=['t_ns'])['t_ns']))].reset_index(drop=True)
    return gt, ign, frames, st


ce.build_gt = build_gt
if sys.argv[1] == '--child':   # event_views.py --child <module> <args...>: that script's main() with the wrapped build_gt
    import importlib; m = sys.argv[2]; sys.argv = [m] + sys.argv[3:]; q = importlib.import_module(m)
    if hasattr(q, 'main'): q.main()   # pd_on_moving_e4 runs at import
    sys.exit()
O, D = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(); CW = D / 'coda_windows'; me = str(Path(__file__).resolve()); X = D / 'baselines_ext'
DEV = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); U = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(); c_ = lambda w: f'coda{w}' if '_' in w else f'coda0_{w}'; tag = lambda b, k: b if k == 1 else f'{b}r{k}'
N = D / 'sins_rerun_deadstereo_23dec'; jobs = []


def run(arm, w, k):
    ds = 'coda_new' if w in U else 'coda'
    if arm == 'S2': return D / f'sins_final_v2/{ds}/{w}_r{k}/{tag("S2", k)}_v2_{c_(w)}'
    n = N / f'abl/P/{ds}/{w}_r{k}'; r = D / f'sins_ablation_v2/P/{ds}/{w}_r{k}'; s = r / 'selected.json'
    if n.exists(): r = n
    elif s.exists() and json.load(open(s))['use'] == 'rerun': r = r.with_name(r.name + '_rerun')
    return r / f'{tag("A2P", k)}_v2_{c_(w)}'


def add(mod, out, *a): out.parent.mkdir(parents=True, exist_ok=True); jobs.append([mod, *map(str, a), '--out', str(out)])


for w in DEV + U:
    g = ('--gt', CW / f'{c_(w)}_gt.csv', '--odom', CW / f'{c_(w)}_odom', '--gap', '0.5')
    for k in (1, 2, 3):
        for arm in ('S2', 'P'): add('persistence', O / f'persistence_g0.5/{arm}/{w}_r{k}.json', '--run', run(arm, w, k), *g)
        if w in U: add('exit_loss_causes', O / f'exit_loss/{w}_r{k}.json', '--run', run('S2', w, k), *g)
    if w in U:
        for t, m in (('EMMC', 'eagermot'), ('EM', 'eagermot'), ('ST', 'simpletrack'), ('DFM', None)):
            o = json.load(open(f'eval/results/final_v2/review/persistence_g0.5/{t}_{w}.json')); r = str(o['run']).replace('/mnt/nas-imperatore/datasets_SINS/derived', str(D)); add('persistence', O / f'persistence_g0.5/{t}/{w}.json', '--run', r, '--method', o['method'], *g)
for k in (1, 2, 3):
    d = O / f'.runs_r{k}'; d.mkdir(parents=True, exist_ok=True)
    for w in U: (d / c_(w)).unlink(missing_ok=True); (d / c_(w)).symlink_to(run('S2', w, k))
    add('per_class', O / f'per_class/joint_v2_r{k}.json', '--windows', *map(c_, U), '--run-tpl', f'{d}/{{w}}', '--bags', CW, '--ignore-order', 'joint')


def one(j):
    r = subprocess.run([sys.executable, me, '--child', *j], capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS='1'))
    if r.returncode: print('ERR', j[0], j[-1], r.stderr[-300:], flush=True)
    return r.returncode != 0


print('jobs', len(jobs), flush=True)
with ThreadPoolExecutor(8) as ex: print('errors', sum(ex.map(one, jobs)), flush=True)
from persistence import summarize   # noqa: E402
res = {}
for n, W, T in (('unseen', U, ('S2', 'P', 'ST', 'EMMC', 'EM', 'DFM')), ('all18', DEV + U, ('S2', 'P'))):
    for t in T:
        ex, idn = [], []
        for f in [O / f'persistence_g0.5/{t}/{w}{s}.json' for w in W for s in (('_r1', '_r2', '_r3') if t in ('S2', 'P') else ('',))]: d = json.load(open(f)); ex += [dict(e, w=Path(d['gt']).name) for e in d['exits']]; idn += d['identity']
        s = res.setdefault(n, {})[t] = summarize(ex, idn); s['still_agents'] = len({(e['w'], e['gid']) for e in ex if e['mode'] == 'any' and e['still']}); g = lambda k, z: s.get(k, {}).get('S', {}).get(z)
        print(n, t, 'still 2/5 s', g('persistence_any_still', '2'), g('persistence_any_still', '5'), 'n', s.get('persistence_any_still', {}).get('n'), '| moving', g('persistence_any_moving', '2'), g('persistence_any_moving', '5'), '| exit', s.get('identity_exit'), '| stop', s.get('identity_stop'))
json.dump(res, open(O / 'persistence.json', 'w'), indent=1)
r = subprocess.run([sys.executable, 'eval/scripts/analysis/exit_loss_causes.py', '--pool', *map(str, sorted((O / 'exit_loss').glob('*.json')))], capture_output=True, text=True); (O / 'exit_loss_pool.txt').write_text(r.stdout + r.stderr); print(r.stdout[-1500:], r.stderr[-300:])
pc = [json.load(open(O / f'per_class/joint_v2_r{k}.json')) for k in (1, 2, 3)]
print('per class', {c: [round(100 * float(np.mean([p['recall'][c]['any'] for p in pc])), 1), round(100 * float(np.mean([p['precision'].get(c, {}).get('right_class', np.nan) for p in pc])), 1)] for c in ('persons', 'vehicles', 'bikes')}, 'no class', [round(100 * float(np.mean([p['no_class'][x] for p in pc])), 1) for x in ('share', 'precision')])
