#!/usr/bin/env python3
"""Leaf-sync audit (laptop request 9/12, read only): does a camera-chain desync explain the bimodal lab 1950 runs?
Per run, the preprocessing lines "[<cam>] leaf sync: depth-detection stamp gap median X ms, p90 Y ms, within tol Z% (N frames)" in
det.log: min within-tol, share of lines < 50%, first wall time (s from the first leaf-sync line) with within-tol < 50%, max median gap.
Lab: final_v2 S2 x6 (NAS sins_final_v2/lab), EXITCLASS B0/XC x3, LATEUNIQUE B0/LU x3; MOTA = mocap metrics.json 'main'.
CODa: S2 final_v2 dev (5 reps) + unseen (3 reps), selected run (selected.json); MOTA = e3 JSON merged. Per camera on CODa.
-> eval/results/final_v2/analysis/leaf_sync_audit_9dec.{json,md}"""
import json, re
from pathlib import Path
D = Path('/mnt/nas-imperatore/datasets_SINS/derived'); R = Path('eval/results')
LS = ['20260519_19' + x for x in ('42', '45', '47', '49', '50', '52')]
PAT = re.compile(r'\[INFO\] \[([\d.]+)\] \[preprocessing_node\]: \[(\w+)\] leaf sync: depth-detection stamp gap median ([\d.]+) ms, p90 ([\d.]+) ms, within tol (\d+)%')


def sync(det):
    L = [(float(t), cam, float(md), float(p9), int(w)) for t, cam, md, p9, w in PAT.findall(Path(det).read_text(errors='replace'))] if det else []
    out = {}
    for cam in sorted({x[1] for x in L}):
        X = [x for x in L if x[1] == cam]; t0 = X[0][0]; low = [x for x in X if x[4] < 50]
        out[cam] = dict(lines=len(X), min_within=min(x[4] for x in X), share_below50=round(len(low) / len(X), 3),
                        first_drop_s=round(low[0][0] - t0, 1) if low else None, max_median_gap_ms=max(x[2] for x in X),
                        tail_below50=bool(X[-1][4] < 50))
    return out


rows = []
def lab(group, arm, k, d, res, tag):
    for s in LS:
        dd = d / f'{s}_r{k}'; det = next(dd.glob('*_logs/det.log'), None)
        m = json.load(open(res / 'mocap' / s / tag / 'metrics.json'))['main']
        rows.append(dict(set='lab', group=group, seq=s[-4:], tag=tag, rep=k, mota=round(100 * m['mota'], 1), run=str(dd), sync=sync(det)))
for k in range(1, 7): lab('final_v2 S2', 'S2', k, D / 'sins_final_v2/lab', R / 'final_v2/lab', 'S2' if k == 1 else f'S2r{k}')
for g, arms in (('exitclass', ('B0', 'XC')), ('lateunique', ('B0', 'LU'))):
    for a in arms:
        for k in (1, 2, 3): lab(g, a, k, D / f'sins_final/dev/{g}/lab/{a}', R / f'dev/{g}/lab/{a}', a if k == 1 else f'{a}r{k}')
for ds, W, reps in (('coda', 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(), 5), ('coda_new', '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(), 3)):
    for w in W:
        for k in range(1, reps + 1):
            t = 'S2' if k == 1 else f'S2r{k}'; base = D / f'sins_final_v2/{ds}/{w}_r{k}'; sel = base / 'selected.json'
            rr = sel.exists() and json.load(open(sel)).get('use') == 'rerun'; dd = Path(str(base) + ('_rerun' if rr else ''))
            j = R / f'final_v2/{ds}/e3/{t}_{w}{"_rerun" if rr else ""}.json'
            if not j.exists(): continue
            det = next(dd.glob('*_logs/det.log'), None)
            rows.append(dict(set='coda', group=f'S2 {"dev" if ds == "coda" else "unseen"}', seq=w, tag=t, rep=k,
                             mota=round(100 * json.load(open(j))['metrics']['merged']['mota'], 1), run=str(dd), sync=sync(det)))
desync = lambda r: any(v['share_below50'] > 0 for v in r['sync'].values())
md = ['# Leaf-sync audit (read only, 9/12)', '', __doc__.split('\n', 1)[1].split('->')[0].strip(), '',
      '## Lab runs', '', '| group | seq | tag | MOTA | min within tol | share < 50% | first drop [s] | max median gap [ms] | ends < 50% |', '|---|---|---|---|---|---|---|---|---|']
for r in [r for r in rows if r['set'] == 'lab']:
    v = r['sync'].get('front_camera') or {}
    md.append(f"| {r['group']} | {r['seq']} | {r['tag']} | {r['mota']} | {v.get('min_within')} | {v.get('share_below50')} | {v.get('first_drop_s')} | {v.get('max_median_gap_ms')} | {v.get('tail_below50')} |")
lab_ = [r for r in rows if r['set'] == 'lab']
summ = {}
for name, f in (('lab all', lambda r: True), ('lab 1950', lambda r: r['seq'] == '1950')):
    rs = [r for r in lab_ if f(r)]; lo = [r for r in rs if r['mota'] < 90]; ds_ = [r for r in rs if desync(r)]
    summ[name] = dict(runs=len(rs), low_mota_lt90=[f"{r['group']} {r['tag']} {r['seq']} {r['mota']}" for r in lo],
                      desync=[f"{r['group']} {r['tag']} {r['seq']} {r['mota']}" for r in ds_],
                      low_and_desync=len([r for r in lo if desync(r)]), low_not_desync=len([r for r in lo if not desync(r)]),
                      desync_not_low=len([r for r in ds_ if r['mota'] >= 90]))
cd = [r for r in rows if r['set'] == 'coda']
summ['coda'] = dict(runs=len(cd), desync_runs=[f"{r['group']} {r['tag']} {r['seq']} {r['mota']} " + json.dumps({c: v['min_within'] for c, v in r['sync'].items()}) for r in cd if desync(r)],
                    min_within_overall={c: min((r['sync'][c]['min_within'] for r in cd if c in r['sync']), default=None) for c in ('front_camera', 'stereo_camera')})
md += ['', '## Summary', '', '```', json.dumps(summ, indent=1), '```']
o = Path('eval/results/final_v2/analysis/leaf_sync_audit_9dec')
json.dump(dict(rule=__doc__, summary=summ, runs=rows), open(o.with_suffix('.json'), 'w'), indent=1); o.with_suffix('.md').write_text('\n'.join(md) + '\n')
print('\n'.join(md))
