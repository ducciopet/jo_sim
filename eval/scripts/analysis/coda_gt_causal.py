#!/usr/bin/env python3
"""Pre-submission review item 5 (11/12): sensitivity of the D / PD F1 on CODa unseen to the GT speed window.
Pure re-scoring of the frozen paper-v2 outputs (SINS S2 x3 + the trackers with velocity-derived states) with coda_eval.py
and the per-window config of the paper's state view (--state-buffer 0.5, baselines --baseline-state debounced), in views:
  paper     centred GT speed [t-0.5, t+0.5], buffer 0.5 s around GT D<->PD transitions (existing JSONs, read back)
  trailing  causal GT speed [t-0.5, t] (--gt-speed-trailing), buffer 0.5 s
  buf0.7    centred, buffer 0.5 + (N_D-1)T = 0.7 s (N_D = 3, classified tracks)
  buf1.2    centred, buffer 0.5 + 0.7 = 1.2 s (N_D = 8, unclassified tracks in the FOV)
F1 from the summed 'full' confusion over the 9 windows (as ablation_v2_extra.state_f1), mean over reps.
-> eval/results/final_v2/review/coda_gt_causal.{json,md}"""
import json, os, subprocess, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import coda_pd_views as C   # noqa: E402
REPO, OUT, WS = C.REPO, C.OUT / 'gt_causal', C.WS
M = {'SINS': ['S2', 'S2r2', 'S2r3'], 'EMMC': ['EMMC'], 'EagerMOT': ['EM'], 'CP(CODa)+ST': ['ST'], 'DFM': ['DFM'], 'CP10+ST': ['CPZ10']}
V = {'trailing': dict(gt_speed_trailing=True), 'buf0.7': dict(state_buffer=0.7), 'buf1.2': dict(state_buffer=1.2)}
D, PD = 'dynamic', 'potentially_dynamic'


def run(job):
    tag, w, view = job
    out = OUT / view / f'{tag}_{w}.json'
    if out.exists(): return 'ok'
    c = json.load(open(C.jpath('state', tag, w)))['config']
    c.update(V[view], out=str(out))
    cmd = [sys.executable, str(REPO / 'eval/coda_eval.py')]
    for k, v in c.items():
        if v is None or v is False: continue
        v = C.fix(v) if isinstance(v, str) else v
        flag = '--' + k.replace('_', '-')
        cmd += [flag] if v is True else [flag, str(v)]
    r = subprocess.run(cmd, capture_output=True, text=True, cwd=REPO)
    return f'FAIL {tag} {w} {view}: {r.stderr[-300:]}' if r.returncode else 'ok'


def f1(files):
    tot = {}
    for f in files:
        c = json.load(open(f))['metrics']['full']['confusion']
        for g, row in c.items():
            for p, n in row.items(): tot[(g, p)] = tot.get((g, p), 0) + n
    out = {}
    for s in (D, PD):
        tp = tot.get((s, s), 0); gt = sum(n for (g, _), n in tot.items() if g == s); pr = sum(n for (_, p), n in tot.items() if p == s)
        out[s] = 100 * 2 * tp / (gt + pr) if gt + pr else float('nan'); out[s + '_gt'] = gt
    return out


if __name__ == '__main__':
    for v in V: (OUT / v).mkdir(parents=True, exist_ok=True)
    jobs = [(t, w, v) for ts in M.values() for t in ts for w in WS for v in V]
    with ProcessPoolExecutor(int(os.environ.get('J', 6))) as ex:
        for r in ex.map(run, jobs):
            if r != 'ok': print(r)
    res = {}
    for name, tags in M.items():
        res[name] = {}
        for view in ('paper', *V):
            reps = [f1([C.jpath('state', t, w) if view == 'paper' else OUT / view / f'{t}_{w}.json' for w in WS]) for t in tags]
            res[name][view] = {k: float(np.mean([r[k] for r in reps])) for k in reps[0]}
    json.dump(res, open(C.OUT / 'coda_gt_causal.json', 'w'), indent=1)
    L = ['| Method | ' + ' | '.join(f'{v} F1 D / PD' for v in ('paper', *V)) + ' |', '|---' * (len(V) + 2) + '|']
    for n, r in res.items():
        L.append(f'| {n} | ' + ' | '.join(f"{r[v][D]:.1f} / {r[v][PD]:.1f}" for v in ('paper', *V)) + ' |')
    L.append('GT rows D / PD (SINS): ' + ', '.join(f"{v} {res['SINS'][v][D + '_gt']:.0f} / {res['SINS'][v][PD + '_gt']:.0f}" for v in ('paper', *V)))
    (C.OUT / 'coda_gt_causal.md').write_text('\n'.join(L) + '\n')
    print('\n'.join(L))
