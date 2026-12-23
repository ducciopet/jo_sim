#!/usr/bin/env python3
"""Persistence across camera exits (full SINS vs arm P, gap 0.5 s, 18 CODa windows, 3 reps; ablation_v2_extra.py part 1) with
the dead-stereo runs replaced by the 23/12 LOQ reruns. Control: 'old' = the stored per-run JSONs.
usage: persist_dead_stereo.py -> eval/results/rescore_23dec/persistence_g0.5 + persistence.json"""
import itertools, json, shutil, subprocess, sys
from math import comb
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent)); import rescore_e4 as E   # noqa: E402
from persistence import summarize   # noqa: E402
src = (Path(__file__).parent / 'ablation_v2_extra.py').read_text(); exec(src[src.index('def share('):src.index('pers = {}')])
OLD = E.R / 'final_v2/ablation/persistence_g0.5'; NEW = E.R / 'rescore_23dec/persistence_g0.5'; N = E.D / 'sins_rerun_deadstereo_23dec'
shutil.copytree(OLD, NEW, dirs_exist_ok=True)
for arm, w, k in (('S2', '2_w2', 2), ('P', '2_w2', 2), ('P', '2_w2', 3)):
    d = N / ('final' if arm == 'S2' else 'abl/P') / f'coda_new/{w}_r{k}'; run = [x for x in d.iterdir() if x.is_dir() and not x.name.endswith('_logs')][0]
    subprocess.run([sys.executable, 'eval/scripts/analysis/persistence.py', '--run', str(run), '--gt', str(E.D / f'coda_windows/coda{w}_gt.csv'), '--odom', str(E.D / f'coda_windows/coda{w}_odom'), '--gap', '0.5', '--out', str(NEW / arm / f'coda_new/{w}_r{k}.json')], check=True, capture_output=True)
IT = [('coda', w) for w in 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split()] + [('coda_new', w) for w in '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()]; out = {}
for name, P in (('old', OLD), ('new', NEW)):
    for sp, it in (('all', IT), ('unseen', IT[9:])):
        win = {}
        for arm in ('S2', 'P'):
            ex, idn, ag = [], [], set(); win[arm] = {}
            for ds, w in it:
                win[arm][w] = []
                for k in (1, 2, 3): d = json.load(open(P / arm / ds / f'{w}_r{k}.json')); ex += d['exits']; idn += d['identity']; win[arm][w] += d['exits']
                ag |= {(w, e['gid']) for e in win[arm][w] if e['mode'] == 'any' and e['still']}
            g = summarize(ex, idn); r = out.setdefault(name, {}).setdefault(sp, {})[arm] = dict(still=g['persistence_any_still']['S'], moving=g['persistence_any_moving']['S'], id_exit=g['identity_exit'], id_stop=g['identity_stop'],
                still_exits=sum(e['mode'] == 'any' and e['still'] for e in ex), still_agents=len(ag)); print(name, sp, arm, r)
        for T in (2, 5):
            v = lambda arm, w: (lambda ok, n: ok / n if n else None)(*share([e for e in win[arm][w] if e['mode'] == 'any' and e['still']], T)); q = [w for _, w in it]
            t = paired([v('P', w) for w in q], [v('S2', w) for w in q]); out[name][sp][f'paired_still_{T}s'] = t; print('   paired', T, t)
json.dump(out, open(E.R / 'rescore_23dec/persistence.json', 'w'), indent=1)
