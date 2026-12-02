#!/usr/bin/env python3
"""FOV-exit fix A/B verdict (2/12): arms EM (A), FP (B), EF (A+B) vs B0 (paper-v2) on CODa dev x3.
1) accuracy rule (rq_cmp.py: sign test 19/27 on FP+FN+IDSW, pooled MOTA, seq veto) for e3 / e3 testing / e3ib / pdprev / state;
2) persistence after camera-FOV exit, gap 0.5 s, per class group (person / vehicle) and still/moving, pooled over windows and reps
   (persistence.py recomputed from the run bags, so the exits carry the class);
3) latency and drops from the manifests.
usage: python3 eval/scripts/analysis/fovexit_cmp.py [--skip-persistence]"""
import json, os, subprocess, sys
from pathlib import Path
N = Path('/mnt/nas-imperatore/datasets_SINS/derived/sins_final/dev/fovexit/coda'); R = Path('eval/results/dev/fovexit/coda')
W = '/mnt/nas-imperatore/datasets_SINS/derived/coda_windows'
WS = ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']; ARMS = ['B0', 'EM', 'FP', 'EF']
def win(w): return f'coda{w}' if '_' in w else f'coda0_{w}'
def rundir(a, w, k):
    d = N/a/f'{w}_r{k}'; s = d/'selected.json'
    use = json.load(open(s)).get('use', 'orig') if s.exists() else 'orig'
    return (N/a/f'{w}_r{k}_rerun') if use == 'rerun' else d
out = {}
print('=== 1) accuracy rule (vs B0)')
for a in ARMS[1:]:
    r = subprocess.run([sys.executable, 'eval/scripts/analysis/rq_cmp.py', 'B0', a], env=dict(os.environ, NO=str(N), RES=str(R)), capture_output=True, text=True)
    print(f'--- {a}\n' + r.stdout + r.stderr[-500:])
    out[f'rule_{a}'] = r.stdout
print('=== 3) latency / drops')
for a in ARMS:
    med, p90, drop, n = [], [], [], 0
    for w in WS:
        for k in (1, 2, 3):
            m = rundir(a, w, k)/'manifest.json'
            if not m.exists(): continue
            j = json.load(open(m)); n += 1
            med.append(j['latency_ms']['median']); p90.append(j['latency_ms']['p90']); drop.append(max(j['dropped_pct'].values()))
    if n:
        import statistics as st
        print(f'{a}: runs {n}, median of medians {st.median(med)} ms, p90 median {st.median(p90)} (max {max(p90)}), p90>100 in {sum(x > 100 for x in p90)}, drops max {max(drop):.2f}%')
        out[f'lat_{a}'] = dict(n=n, med=st.median(med), p90_med=st.median(p90), p90_max=max(p90), over=sum(x > 100 for x in p90), drop_max=max(drop))
if '--skip-persistence' not in sys.argv:
    print('=== 2) persistence after FOV exit, gap 0.5 s, by class')
    for a in ARMS:
        files = []
        for w in WS:
            for k in (1, 2, 3):
                d = rundir(a, w, k)
                bags = [b for b in d.glob(f'{a}*_v2_{win(w)}') if b.is_dir()] if d.exists() else []
                if not bags: continue
                o = R/a/'persistence_g05'/f'{a}_{w}_r{k}.json'; o.parent.mkdir(parents=True, exist_ok=True)
                if not o.exists():
                    subprocess.run([sys.executable, 'eval/scripts/analysis/persistence.py', '--run', str(bags[0]), '--gt', f'{W}/{win(w)}_gt.csv',
                                    '--odom', f'{W}/{win(w)}_odom', '--gap', '0.5', '--out', str(o)], capture_output=True)
                if o.exists(): files.append(str(o))
        if not files: continue
        r = subprocess.run([sys.executable, 'eval/scripts/analysis/persistence.py', '--pool', *files, '--label', a], capture_output=True, text=True)
        s = json.loads(r.stdout); out[f'pers_{a}'] = s
        def g(key, t): v = s.get(key); return f"{v['S'][t]:.2f} (n {v['n']})" if v else '-'
        print(f"{a} ({len(files)} runs): person moving S(2)/S(5) {g('persistence_any_moving_person','2')} / {g('persistence_any_moving_person','5')}; "
              f"person still {g('persistence_any_still_person','2')} / {g('persistence_any_still_person','5')}; "
              f"cyclist moving {g('persistence_any_moving_cyclist','2')} / {g('persistence_any_moving_cyclist','5')}; cyclist still {g('persistence_any_still_cyclist','2')} / {g('persistence_any_still_cyclist','5')}; "
              f"vehicle moving {g('persistence_any_moving_vehicle','2')} / {g('persistence_any_moving_vehicle','5')}; "
              f"vehicle still {g('persistence_any_still_vehicle','2')} / {g('persistence_any_still_vehicle','5')}; "
              f"identity at exit {s.get('identity_exit', {}).get('same_rate')}")
json.dump(out, open(R/'fovexit_verdict.json', 'w'), indent=1)
