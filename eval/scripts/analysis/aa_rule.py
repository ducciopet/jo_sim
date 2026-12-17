"""A/A calibration of rq_cmp on G0 alone: how often does the rule adopt or veto when both arms are G0?
Arms drawn from G0's 5 reps (vehmem2 1 2 3 4 6 = G0, G0r2..G0r5 in the smcmp RES tree), 5 reps per arm.
(a) bootstrap with replacement (rep pairs with the same rep are ties); (b) all 2-vs-3 splits without replacement (veto only)."""
import json, itertools, sys, numpy as np
from math import comb
from pathlib import Path
R = Path(sys.argv[1]); WS = ['w1','w2','w3','10_w1','10_w2','10_w3','10_w4','10_w5','16_w1']
SEQ = {'0': ['w1','w2','w3'], '10': [w for w in WS if w.startswith('10_')], '16': ['16_w1']}
VIEWS = ['e3','e3/test','e3ib','e3ib/test','pdprev','pdprev/test','state']
tag = lambda k: 'G0' if k == 1 else f'G0r{k}'
M = {v: {k: {w: json.load(open(R/'G0'/v/f'{tag(k)}_{w}.json'))['metrics']['full'] for w in WS} for k in range(1, 6)} for v in VIEWS}
err = lambda m: m['fp'] + m['fn'] + m['idsw']
P19 = sum(comb(27, i) for i in range(19, 28)) / 2**27
def pooled(v, k, ws):
    g = sum(M[v][k][w]['num_gt'] for w in ws); return 100 * (1 - sum(err(M[v][k][w]) for w in ws) / g)
def rule(ref, arm):
    out = {}
    for v in VIEWS:
        win = sum(err(M[v][a][w]) < err(M[v][r][w]) for w in WS for r, a in zip(ref, arm)); n = len(WS) * len(ref)
        p = sum(comb(n, i) for i in range(win, n + 1)) / 2**n
        veto = {s: np.mean([pooled(v, a, ws) for a in arm]) < min(pooled(v, r, ws) for r in ref) for s, ws in SEQ.items()}
        out[v] = (p <= P19, veto)
    return out
rng = np.random.default_rng(0); N = 5000
adopt = {v: 0 for v in VIEWS}; veto = {(v, s): 0 for v in VIEWS for s in SEQ}; anyveto = 0; adopt_e3_noveto = 0
for _ in range(N):
    ref, arm = list(rng.integers(1, 6, 5)), list(rng.integers(1, 6, 5))
    o = rule(ref, arm); av = False
    for v in VIEWS:
        adopt[v] += o[v][0]
        for s in SEQ: veto[(v, s)] += o[v][1][s]; av |= o[v][1][s]
    anyveto += av; adopt_e3_noveto += o['e3'][0] and not av
print(f'(a) bootstrap {N} draws, 5 vs 5 reps of G0')
print('  false ADOPT rate per view:', {v: round(adopt[v] / N, 3) for v in VIEWS})
print('  false ADOPT on e3 with no veto anywhere:', round(adopt_e3_noveto / N, 3))
print('  VETO rate per view x seq:'); [print(f'    {v:12s}', {s: round(veto[(v, s)] / N, 3) for s in SEQ}) for v in VIEWS]
print('  P(at least one veto in the 21 checks):', round(anyveto / N, 3))
vs = {(v, s): 0 for v in VIEWS for s in SEQ}; n = 0; anyv = 0
for arm in itertools.combinations(range(1, 6), 2):
    ref = [k for k in range(1, 6) if k not in arm]; n += 1; a = False
    for v in VIEWS:
        for s, ws in SEQ.items():
            x = np.mean([pooled(v, k, ws) for k in arm]) < min(pooled(v, k, ws) for k in ref); vs[(v, s)] += x; a |= x
    anyv += a
print('(b) 10 splits 2 arm reps vs 3 ref reps (no replacement): veto count per view x seq')
[print(f'    {v:12s}', {s: vs[(v, s)] for s in SEQ}) for v in VIEWS]; print('  splits with at least one veto:', anyv, '/', n)
print('G0 per-rep pooled MOTA per view / seq:')
for v in VIEWS: print(f'  {v:12s}', {s: [round(pooled(v, k, ws), 1) for k in range(1, 6)] for s, ws in SEQ.items()})
