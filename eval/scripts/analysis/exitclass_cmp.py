#!/usr/bin/env python3
"""EXITCLASS A/B verdict (v3 point 3, 08/12): XC (track_exit_class_heir 1.0 m / 2.0 s) vs B0 (paper-v2 profile, same binary) on
CODa dev x3 (chain_exitclass_ab.sh). Pure analysis of the run outputs.
1) decision rule (rq_cmp.py, as NW/RQ/FOVEXIT): e3 paired sign test 19/27 on FP+FN+IDSW, pooled MOTA, per-seq veto; also for
   e3 testing / e3ib / pdprev / state;
2) pooled FP, FN, IDSW (e3, level full) and PD / D F1 (state view and pdprev) per arm, mean (range) over reps;
3) heirs per run: the last "exit class heirs: N" total in each XC det.log;
4) exit_loss_causes.py --gap 0.5 per run, pooled per arm: share of losses after a camera exit that land on a static re-born track
   (other_track_static), the limitation the switch targets (26.8% on dev in S2);
5) latency and drops from the manifests.
-> eval/results/dev/exitclass/coda/exitclass_verdict.json"""
import json, os, statistics as st, subprocess, sys, re
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
N = Path('/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/exitclass/coda'); R = Path('eval/results/dev/exitclass/coda')
W = '/mnt/nas-imperatore/datasets_SINS/derived/coda_windows'; PY = sys.executable
WS = ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']; ARMS = ['B0', 'XC']
win = lambda w: f'coda{w}' if '_' in w else f'coda0_{w}'
tag = lambda a, k: a if k == 1 else f'{a}r{k}'


def sel(a, w, k):
    d = N / a / f'{w}_r{k}'; s = d / 'selected.json'
    rr = s.exists() and json.load(open(s)).get('use', 'orig') == 'rerun'
    return rr, (N / a / f'{w}_r{k}_rerun' if rr else d)


out = {}
r = subprocess.run([PY, 'eval/scripts/analysis/rq_cmp.py', 'B0', 'XC'], env=dict(os.environ, NO=str(N), RES=str(R)), capture_output=True, text=True)
out['rule'] = r.stdout; print('=== 1) decision rule XC vs B0\n' + r.stdout + r.stderr[-400:])

print('=== 2) pooled counts and state F1')
for a in ARMS:
    reps = []
    for k in (1, 2, 3):
        def J(view, w):
            rr, _ = sel(a, w, k); return json.load(open(R / a / view / f'{tag(a, k)}_{w}{"_rerun" if rr else ""}.json'))['metrics']['full']
        e3 = [J('e3', w) for w in WS]; s = {x: sum(m[x] for m in e3) for x in ('fp', 'fn', 'idsw', 'num_gt')}
        f1 = {}
        for view in ('state', 'pdprev'):
            C = {}
            for w in WS:
                for g, row in J(view, w)['confusion'].items():
                    for p, n in row.items(): C.setdefault(g, {}).setdefault(p, 0); C[g][p] += n
            for c in ('dynamic', 'potentially_dynamic'):
                tp = C.get(c, {}).get(c, 0); rown = sum(v for p, v in C.get(c, {}).items()); col = sum(C.get(g, {}).get(c, 0) for g in C)
                pr, rc = (tp / col if col else 0), (tp / rown if rown else 0)
                f1[f'{view}_{c}'] = 100 * 2 * pr * rc / (pr + rc) if pr + rc else 0.0
        reps.append(dict(s, mota=100 * (1 - (s['fp'] + s['fn'] + s['idsw']) / s['num_gt']), **f1))
    out[f'counts_{a}'] = reps
    mm = lambda key: f"{np.mean([x[key] for x in reps]):.1f} ({min(x[key] for x in reps):.1f}-{max(x[key] for x in reps):.1f})"
    print(f"{a}: MOTA {mm('mota')} FP {mm('fp')} FN {mm('fn')} IDSW {mm('idsw')} | F1 PD state {mm('state_potentially_dynamic')} pdprev {mm('pdprev_potentially_dynamic')} "
          f"| F1 D state {mm('state_dynamic')}")

print('=== 3) heirs per run (XC)')
H = {}
for w in WS:
    for k in (1, 2, 3):
        _, d = sel('XC', w, k); logs = list(d.glob('XC*_logs/det.log'))
        v = [int(x) for x in re.findall(r'exit class heirs: (\d+)', logs[0].read_text(errors='replace'))] if logs else []
        H[f'{w}_r{k}'] = max(v) if v else 0
out['heirs'] = H; print(H, 'total', sum(H.values()))

print('=== 4) exit losses, gap 0.5 s')
def el(j):
    a, w, k = j; _, d = sel(a, w, k); bags = [b for b in d.glob(f'{a}*_v2_{win(w)}') if b.is_dir()]
    o = R / a / 'exit_loss_g05' / f'{a}_{w}_r{k}.json'; o.parent.mkdir(parents=True, exist_ok=True)
    if bags and not o.exists():
        subprocess.run([PY, 'eval/scripts/analysis/exit_loss_causes.py', '--run', str(bags[0]), '--gt', f'{W}/{win(w)}_gt.csv',
                        '--odom', f'{W}/{win(w)}_odom', '--gap', '0.5', '--out', str(o)], capture_output=True)
    return a, o
with ThreadPoolExecutor(4) as ex: res = list(ex.map(el, [(a, w, k) for a in ARMS for w in WS for k in (1, 2, 3)]))
for a in ARMS:
    fs = [str(o) for aa, o in res if aa == a and o.exists()]
    r = subprocess.run([PY, 'eval/scripts/analysis/exit_loss_causes.py', '--pool', *fs], capture_output=True, text=True)
    try: s = json.loads(r.stdout)
    except Exception: s = dict(raw=r.stdout[-2000:])
    out[f'exit_loss_{a}'] = dict(files=len(fs), summary=s.get('summary', s)); print(a, len(fs), 'files:', json.dumps(s.get('summary', s))[:900])

print('=== 5) latency / drops')
for a in ARMS:
    med, p90, drop = [], [], []
    for w in WS:
        for k in (1, 2, 3):
            m = sel(a, w, k)[1] / 'manifest.json'
            if m.exists():
                j = json.load(open(m)); med.append(j['latency_ms']['median']); p90.append(j['latency_ms']['p90']); drop.append(max(j['dropped_pct'].values()))
    out[f'lat_{a}'] = dict(n=len(med), med=st.median(med), p90_med=st.median(p90), p90_max=max(p90), over=sum(x > 100 for x in p90), drop_max=max(drop))
    print(a, out[f'lat_{a}'])
json.dump(out, open(R / 'exitclass_verdict.json', 'w'), indent=1, default=float)
