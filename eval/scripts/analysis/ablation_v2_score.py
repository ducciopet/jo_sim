#!/usr/bin/env python3
"""L5 leave-one-out ablation on paper-v2 (chain_ablation_v2*.sh, ended 04/12 21:31): every arm vs full SINS (S2), from the
JSONs already written by run_final.sh with the final evaluators (pure analysis, no runs).
  CODa: e3 view (--ignore-undefined), metrics 'merged' as in make_final_tables.py; rerun choice from the NAS
        <item>_r<k>/selected.json (use: rerun -> <tag>_<w>_rerun.json). S2 = final_v2/coda{,_new}/e3 S2 S2r2 S2r3.
        Splits: dev (9 windows), unseen (9), all (18 windows pooled). Z/T: the 8 windows of seqs 0 and 10.
  Lab : mocap evaluator summary.json (alignment per tag, 1 m match, dyn 0.3; reruns already resolved by score_lab), 6 seqs;
        S2 = final_v2/lab/mocap S2..S2r6 (6 reps).
Statistics = bootstrap_claims.py rule (reps averaged per window, exact sign + permutation tests on windows, paired cluster
bootstrap with cluster = window only when >= 10 clusters, n 10000, seed 0; verdict better/worse only if CI and both tests agree).
-> eval/results/final_v2/ablation/ablation_v2_summary.json (+ per-window table) ; copy to the NAS sins_ablation_v2/scores/"""
import itertools, json, re
from math import comb
from pathlib import Path
import numpy as np
NAS = Path('/mnt/nas-imperatore/datasets_SINS/derived/sins_ablation_v2')
A = Path('eval/results/ablation_v2'); F = Path('eval/results/final_v2'); O = F / 'ablation'
DEV = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); NEW = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
ZT = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5'.split()
LABS = ['20260519_19' + x for x in ('42', '45', '47', '49', '50', '52')]
NAMES = dict(P='persistence off', S='semantic decay off', L='leaf connectivity off', D='disocclusion off', A='static anchor off',
             M='mergebus (old fragment merge)', G='grid ground (lab)', O='LiDAR-only (no camera)', Z='ZED only', T='stereo only')
LOADED = []


def claims(ea, eb, gt, W, n=10000, seed=0):
    """bootstrap_claims.py, --cluster window: A = arm, B = S2; returns dict."""
    pooled = lambda e, i: 100 * (1 - e[i].sum() / gt[i].sum())
    allw = np.arange(len(W)); dm = (eb - ea) / gt
    wins, losses = int((dm > 0).sum()), int((dm < 0).sum()); k = wins + losses
    p_sign = min(1.0, 2 * sum(comb(k, j) for j in range(max(wins, losses), k + 1)) / 2 ** k) if k else 1.0
    diff = eb - ea
    flips = np.array(list(itertools.product([1, -1], repeat=len(W)))) if len(W) <= 20 else \
        np.random.default_rng(seed).choice([1, -1], size=(100000, len(W)))
    p_perm = float(np.mean(np.abs(flips @ diff) >= abs(diff.sum()) - 1e-9))
    ci = None
    if len(W) >= 10:
        rng = np.random.default_rng(seed)
        boot = [pooled(ea, i) - pooled(eb, i) for i in (rng.integers(0, len(W), len(W)) for _ in range(n))]
        ci = [float(x) for x in np.percentile(boot, [2.5, 97.5])]
    if ci is None:
        v = 'comparable (<10 clusters: exact tests only)' if not (p_sign < .05 and p_perm < .05) else \
            ('arm better (exact tests only, <10 clusters)' if wins > losses else 'arm worse (exact tests only, <10 clusters)')
    elif ci[0] > 0 and p_sign < .05 and p_perm < .05 and wins > losses: v = 'arm better'
    elif ci[1] < 0 and p_sign < .05 and p_perm < .05 and losses > wins: v = 'arm worse'
    else: v = 'comparable'
    return dict(arm=pooled(ea, allw), s2=pooled(eb, allw), diff=pooled(ea, allw) - pooled(eb, allw), ci95=ci,
                arm_better_windows=wins, nonzero_windows=k, p_sign=p_sign, p_perm=p_perm, verdict=v)


def coda_err(arm, ds, w, rep):
    """errors, num_gt, recall pieces of one arm window rep (rerun chosen by the NAS selected.json)."""
    tag = f'A2{arm}' + ('' if rep == 1 else f'r{rep}'); sfx = ''
    sel = NAS / arm / ds / f'{w}_r{rep}' / 'selected.json'
    if sel.exists():
        s = json.load(open(sel)); sfx = '_rerun' if s['use'] == 'rerun' else ''
        if s['loaded']: LOADED.append(f'{arm}/{ds}/{w}_r{rep}')
    return json.load(open(A / arm / ds / 'e3' / f'{tag}_{w}{sfx}.json'))['metrics']['merged']


def s2_err(ds, w, rep):
    return json.load(open(F / ds / 'e3' / (f'S2_{w}.json' if rep == 1 else f'S2r{rep}_{w}.json')))['metrics']['merged']


def coda_split(arm, items):
    """items: list of (ds, window). Returns claims + per-rep pooled MOTA/recall/precision of the arm and S2."""
    def mat(get):
        M = [[get(ds, w, r) for ds, w in items] for r in (1, 2, 3)]
        e = np.array([[m['fp'] + m['fn'] + m['idsw'] for m in row] for row in M], float)
        gt = np.array([m['num_gt'] for m in M[0]], float)
        reps = []
        for row in M:
            s = {k: sum(m[k] for m in row) for k in ('fp', 'fn', 'idsw', 'num_gt')}; tp = s['num_gt'] - s['fn']
            reps.append(dict(mota=100 * (1 - (s['fp'] + s['fn'] + s['idsw']) / s['num_gt']), recall=100 * tp / s['num_gt'],
                             precision=100 * tp / max(1, tp + s['fp'])))
        return e.mean(0), gt, reps
    ea, ga, ra = mat(lambda ds, w, r: coda_err(arm, ds, w, r)); eb, gb, rb = mat(s2_err)
    assert (ga == gb).all(), (arm, 'num_gt differs from S2')
    W = [f'{ds}:{w}' for ds, w in items]
    c = claims(ea, eb, ga, W)
    c.update(arm_reps=ra, s2_reps=rb, per_window={w: dict(gt=int(g), arm=100 * (1 - x / g), s2=100 * (1 - y / g))
                                                  for w, g, x, y in zip(W, ga, ea, eb)})
    return c


def lab(arm):
    S = json.load(open(A / arm / 'lab/mocap/summary.json'))['methods']; R = json.load(open(F / 'lab/mocap/summary.json'))['methods']
    ta = [f'A2{arm}', f'A2{arm}r2', f'A2{arm}r3']; tb = ['S2'] + [f'S2r{k}' for k in range(2, 7)]
    g = lambda M, t, s: M[t]['per_seq'][s]['0.3']
    e = lambda M, T: np.array([np.mean([g(M, t, s)['fp'] + g(M, t, s)['fn'] + g(M, t, s)['idsw'] for t in T]) for s in LABS])
    gt = np.array([g(S, ta[0], s)['num_gt'] for s in LABS], float)
    assert (gt == np.array([g(R, 'S2', s)['num_gt'] for s in LABS])).all()
    rep = lambda M, t: 100 * (1 - sum(g(M, t, s)['fp'] + g(M, t, s)['fn'] + g(M, t, s)['idsw'] for s in LABS) / gt.sum())
    c = claims(e(S, ta), e(R, tb), gt, LABS)
    c.update(arm_reps=[rep(S, t) for t in ta], s2_reps=[rep(R, t) for t in tb],
             per_seq={s: dict(gt=int(x), arm=100 * (1 - a / x), s2=100 * (1 - b / x)) for s, x, a, b in zip(LABS, gt, e(S, ta), e(R, tb))})
    return c


out = dict(rule=__doc__, arms={})
for arm in 'P S L D A M G O Z T'.split():
    r = out['arms'][arm] = dict(name=NAMES[arm])
    if (A / arm / 'lab/mocap/summary.json').exists(): r['lab'] = lab(arm)
    if arm in 'ZT': r['coda_seq0_10'] = coda_split(arm, [('coda', w) for w in ZT]); continue
    if arm == 'G': continue
    r['coda_dev'] = coda_split(arm, [('coda', w) for w in DEV])
    r['coda_unseen'] = coda_split(arm, [('coda_new', w) for w in NEW])
    r['coda_all'] = coda_split(arm, [('coda', w) for w in DEV] + [('coda_new', w) for w in NEW])
out['loaded_runs_kept'] = LOADED = sorted(set(LOADED))
O.mkdir(parents=True, exist_ok=True); json.dump(out, open(O / 'ablation_v2_summary.json', 'w'), indent=1)
f = lambda x: f'{x:+5.1f}'
print(f'{"arm":4s} {"split":12s} {"arm":>6s} {"S2":>6s} {"diff":>6s}  CI95            wins   p_sign p_perm verdict')
for arm, r in out['arms'].items():
    for sp, c in r.items():
        if sp == 'name': continue
        ci = f'[{c["ci95"][0]:+.1f},{c["ci95"][1]:+.1f}]' if c['ci95'] else 'n/a'
        print(f'{arm:4s} {sp:12s} {c["arm"]:6.1f} {c["s2"]:6.1f} {f(c["diff"])}  {ci:15s} {c["arm_better_windows"]:2d}/{c["nonzero_windows"]:<2d} '
              f'{c["p_sign"]:.3f}  {c["p_perm"]:.3f}  {c["verdict"]}')
print('loaded runs kept (both orig and rerun flagged):', LOADED)
