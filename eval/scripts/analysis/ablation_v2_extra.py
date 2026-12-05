#!/usr/bin/env python3
"""L5 ablation, extra scoring for paper section 05/06 (laptop request 05/12; pure analysis of existing outputs, no runs).
1) Persistence arm P vs S2 after camera-FOV exits, CODa dev + unseen, 3 reps (lab: GT has no in_fov column -> not available):
   persistence.py --gap 0.5 recomputed from the run bags (NAS) for BOTH P and S2 with the same code (event records carry the
   GT agent id), plus the strict gap-0 per-run JSONs already written by run_final. Per split: KM S(1/2/5 s) and median,
   moving/still, any id and same id; identity same-rate at exit/stop; sample sizes = exit events (over reps) and distinct GT
   agents (per window, rep-independent). Paired test across windows: per window the arm-minus-S2 difference of the share of
   exits still matched at 2 s (and 5 s) among exits not censored before that time, reps pooled; exact sign + permutation,
   only on windows with >= 1 usable exit in both; < 6 such windows -> "n too small to claim a difference".
   PD F1 of the pdprev view (still agents outside the FOV scored when previously observable), and of e3 for reference.
2) Every arm vs S2: F1 D, F1 PD (state view, state-buffer 0.5, summed 'full' confusion as make_final_tables.state_f1) and
   false reports per minute (FP of e3 'merged' / (frames/10/60)); CODa dev/unseen/all; lab = mocap summary dyn 0.3 'full'
   (false/min as lab_baselines_final.py). Mean and range over reps; reruns per NAS selected.json.
-> eval/results/final_v2/ablation/ablation_v2_extra.json (+ per-run persistence JSONs under ablation/persistence_g0.5/)"""
import itertools, json, subprocess, sys
from math import comb
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
sys.path.insert(0, 'eval/scripts/analysis')
from make_final_tables import state_f1   # noqa: E402
NAS = Path('/mnt/nas-imperatore/datasets_SINS/derived'); NA = NAS / 'sins_ablation_v2'; NF = NAS / 'sins_final_v2'; CW = NAS / 'coda_windows'
A = Path('eval/results/ablation_v2'); F = Path('eval/results/final_v2'); O = F / 'ablation'; PO = O / 'persistence_g0.5'
PY = str(Path.home() / '.venvs/sins_eval/bin/python')
DEV = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); NEW = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
SPL = dict(dev=[('coda', w) for w in DEV], unseen=[('coda_new', w) for w in NEW]); SPL['all'] = SPL['dev'] + SPL['unseen']
LABS = ['20260519_19' + x for x in ('42', '45', '47', '49', '50', '52')]
win = lambda w: f'coda{w}' if '_' in w else f'coda0_{w}'
tag = lambda base, k: base if k == 1 else f'{base}r{k}'


def sel(root, ds, w, k):
    s = root / ds / f'{w}_r{k}' / 'selected.json'
    return '_rerun' if s.exists() and json.load(open(s))['use'] == 'rerun' else ''


def run_bag(arm, ds, w, k):
    if arm == 'S2':
        return NF / ds / f'{w}_r{k}{sel(NF, ds, w, k)}' / f'{tag("S2", k)}_v2_{win(w)}'
    return NA / arm / ds / f'{w}_r{k}{sel(NA / arm, ds, w, k)}' / f'{tag("A2" + arm, k)}_v2_{win(w)}'


# ---------- 1) persistence, gap 0.5, P and S2
jobs = []
for arm in ('S2', 'P'):
    for ds, w in SPL['all']:
        for k in (1, 2, 3):
            o = PO / arm / ds / f'{w}_r{k}.json'
            if not o.exists():
                jobs.append([PY, 'eval/scripts/analysis/persistence.py', '--run', str(run_bag(arm, ds, w, k)), '--gt', str(CW / f'{win(w)}_gt.csv'),
                             '--odom', str(CW / f'{win(w)}_odom'), '--gap', '0.5', '--out', str(o)])


def job(c):
    Path(c[-1]).parent.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(c, capture_output=True, text=True)
    if r.returncode: print('FAIL', c[-1], r.stderr[-400:], flush=True)


print(f'persistence jobs: {len(jobs)}', flush=True)
with ThreadPoolExecutor(8) as ex: list(ex.map(job, jobs))
sys.path.insert(0, 'eval/scripts/analysis')
from persistence import summarize   # noqa: E402


def share(exits, T):
    """exits (mode any) -> (#still matched at T, #usable: matched at T or ended before T); censored before T excluded."""
    ok = sum(e['time'] >= T for e in exits); ended = sum(e['observed'] and e['time'] < T for e in exits)
    return ok, ok + ended


def paired(da, db):
    """da/db: per-window values (None = unusable). Exact sign + permutation on the windows usable in both."""
    d = np.array([a - b for a, b in zip(da, db) if a is not None and b is not None])
    n = len(d)
    if n < 6: return dict(windows=n, verdict='n too small to claim a difference')
    w, l = int((d > 0).sum()), int((d < 0).sum()); m = w + l
    ps = min(1.0, 2 * sum(comb(m, j) for j in range(max(w, l), m + 1)) / 2 ** m) if m else 1.0
    fl = np.array(list(itertools.product([1, -1], repeat=n))) if n <= 18 else np.random.default_rng(0).choice([1, -1], (100000, n))
    pp = float(np.mean(np.abs(fl @ d) >= abs(d.sum()) - 1e-9))
    v = ('arm higher' if w > l else 'arm lower') if ps < .05 and pp < .05 else 'no significant difference'
    return dict(windows=n, mean_diff=float(d.mean()), arm_higher=w, nonzero=m, p_sign=ps, p_perm=pp, verdict=v)


pers = {}
for sp, items in SPL.items():
    r = pers[sp] = {}
    perwin = {}
    for arm in ('S2', 'P'):
        ex, idn, ags = [], [], {'moving': set(), 'still': set()}
        perwin[arm] = {}
        for ds, w in items:
            ew = []
            for k in (1, 2, 3):
                d = json.load(open(PO / arm / ds / f'{w}_r{k}.json')); ex += d['exits']; idn += d['identity']; ew += d['exits']
                for e in d['exits']:
                    if e['mode'] == 'any': ags['still' if e['still'] else 'moving'].add((w, e['gid']))
            perwin[arm][w] = ew
        g0 = [A / 'P' / ds / 'persistence' / f'{tag("A2P", k)}_{w}.json' if arm == 'P' else
              F / ds / 'persistence' / f'{tag("S2", k)}_{w}.json' for ds, w in items for k in (1, 2, 3)]
        e0, i0 = [], []
        for f in g0:
            d = json.load(open(f)); e0 += d['exits']; i0 += d['identity']
        r[arm] = dict(gap0_5=summarize(ex, idn), gap0_strict=summarize(e0, i0),
                      exit_events_over_reps=dict(moving=sum(1 for e in ex if e['mode'] == 'any' and not e['still']),
                                                 still=sum(1 for e in ex if e['mode'] == 'any' and e['still'])),
                      distinct_agents=dict(moving=len(ags['moving']), still=len(ags['still'])))
    tests = {}
    for still in (False, True):
        for T in (2, 5):
            def v(arm, w):
                ok, n = share([e for e in perwin[arm][w] if e['mode'] == 'any' and e['still'] == still], T)
                return ok / n if n else None
            ws = [w for _, w in items]
            tests[f'{"still" if still else "moving"}_matched_at_{T}s'] = paired([v('P', w) for w in ws], [v('S2', w) for w in ws])
    r['paired_windows_P_vs_S2'] = tests


# ---------- PD F1 (pdprev and e3) and 2) state F1 + false/min for every arm
def coda_json(arm, ds, view, w, k):
    if arm == 'S2': return json.load(open(F / ds / view / f'{tag("S2", k)}_{w}.json'))['metrics']
    return json.load(open(A / arm / ds / view / f'{tag("A2" + arm, k)}_{w}{sel(NA / arm, ds, w, k)}.json'))['metrics']


def coda_stats(arm, items):
    reps = []
    for k in (1, 2, 3):
        st = [coda_json(arm, ds, 'state', w, k)['full'] for ds, w in items]
        pdp = [coda_json(arm, ds, 'pdprev', w, k)['full'] for ds, w in items]
        e3 = [coda_json(arm, ds, 'e3', w, k) for ds, w in items]
        f = state_f1(st); fp = state_f1(pdp); fe = state_f1([m['full'] for m in e3])
        fpm = sum(m['merged']['fp'] for m in e3) / (sum(m['merged']['num_frames'] for m in e3) / 10 / 60)
        reps.append(dict(f1_D=f['dynamic'], f1_PD=f['potentially_dynamic'], false_per_min=fpm,
                         f1_PD_pdprev=fp['potentially_dynamic'], f1_PD_e3=fe['potentially_dynamic']))
    return reps


def lab_stats(arm):
    if arm == 'S2': M = json.load(open(F / 'lab/mocap/summary.json'))['methods']; T = ['S2'] + [f'S2r{k}' for k in range(2, 7)]
    else: M = json.load(open(A / arm / 'lab/mocap/summary.json'))['methods']; T = [tag('A2' + arm, k) for k in (1, 2, 3)]
    reps = []
    for t in T:
        ms = [M[t]['per_seq'][s]['0.3'] for s in LABS]; f = state_f1(ms)
        reps.append(dict(f1_D=f['dynamic'], f1_PD=f['potentially_dynamic'],
                         false_per_min=sum(m['fp'] for m in ms) / (sum(m['num_frames'] for m in ms) / 10 / 60)))
    return reps


def agg(reps):
    return {k: dict(mean=float(np.nanmean([r[k] for r in reps])), min=float(np.nanmin([r[k] for r in reps])),
                    max=float(np.nanmax([r[k] for r in reps]))) for k in reps[0]}


for sp, items in SPL.items():
    for arm in ('S2', 'P'):
        pers[sp][arm]['pd_f1'] = agg([{k: r[k] for k in ('f1_PD_pdprev', 'f1_PD_e3')} for r in coda_stats(arm, items)])
state = {}
for arm in ['S2'] + 'P S L D A M O G'.split():
    s = state[arm] = {}
    if arm == 'S2' or (A / arm / 'lab/mocap/summary.json').exists(): s['lab'] = agg(lab_stats(arm))
    if arm != 'G':
        for sp, items in SPL.items(): s[f'coda_{sp}'] = agg(coda_stats(arm, items))
out = dict(rule=__doc__, persistence_P_vs_S2=pers, persistence_lab='not available: the lab mocap GT has no camera-FOV flag',
           state_f1_false_per_min=state)
json.dump(out, open(O / 'ablation_v2_extra.json', 'w'), indent=1)
# ---------- print
for sp in SPL:
    print(f'== persistence {sp}')
    for arm in ('S2', 'P'):
        r = pers[sp][arm]; g = r['gap0_5']
        f = lambda k, t: (g.get(k, {}).get('S', {}).get(t), g.get(k, {}).get('n'))
        print(f"  {arm:3s} moving S2s/S5s {f('persistence_any_moving','2')[0]}/{f('persistence_any_moving','5')[0]} (exits {r['exit_events_over_reps']['moving']}, agents {r['distinct_agents']['moving']}) "
              f"| still {f('persistence_any_still','2')[0]}/{f('persistence_any_still','5')[0]} (exits {r['exit_events_over_reps']['still']}, agents {r['distinct_agents']['still']}) "
              f"| id exit {g.get('identity_exit',{}).get('same_rate')} (n {g.get('identity_exit',{}).get('n')}) stop {g.get('identity_stop',{}).get('same_rate')} (n {g.get('identity_stop',{}).get('n')}) "
              f"| PD F1 pdprev {r['pd_f1']['f1_PD_pdprev']['mean']:.1f} e3 {r['pd_f1']['f1_PD_e3']['mean']:.1f}")
    for k, t in pers[sp]['paired_windows_P_vs_S2'].items(): print('   ', k, t)
print('== state F1 / false per min (mean over reps)')
for arm, s in state.items():
    print(f'  {arm:3s} ' + ' | '.join(f"{sp} D {v['f1_D']['mean']:.1f} PD {v['f1_PD']['mean']:.1f} fpm {v['false_per_min']['mean']:.2f}" for sp, v in s.items()))
