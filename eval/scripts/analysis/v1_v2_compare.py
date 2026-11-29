#!/usr/bin/env python3
"""paper-v1 (SF) vs paper-v2 (S2) finals, per dataset (29/11): latency/drops from the manifests of the selected run per item x rep,
and pooled accuracy over the items (mean and range over reps). Pure analysis of existing outputs."""
import json, numpy as np
from pathlib import Path
NAS = Path('/mnt/nas-imperatore/datasets_SINS/derived')
V = {'v1': ('SF', NAS / 'sins_final', Path('eval/results/final')), 'v2': ('S2', NAS / 'sins_final_v2', Path('eval/results/final_v2'))}
CT = ['w1', 'w2', 'w3', '10_w1', '10_w2', '10_w3', '10_w4', '10_w5', '16_w1']; C12 = [f'{s}_w{i}' for s in (11, 12) for i in (1, 2, 3)]
SETS = [('CODa 2/3/18', 'coda_new', ['2_w1', '2_w2', '2_w3', '2_w4', '3_w1', '3_w2', '18_w1', '18_w2', '18_w3'], 3),
        ('CODa tuning', 'coda', CT, 5), ('CODa 11/12', 'coda', C12, 3),
        ('KITTI', 'kitti', [f'{i:04d}' for i in range(21)], 3),
        ('DOALS', 'doals', ['hauptgebaeude_1', 'hauptgebaeude_2', 'niederdorf_1', 'niederdorf_2', 'station_1', 'station_2', 'shopville_1', 'shopville_2'], 3),
        ('JRDB', 'jrdb', ['forbes', 'huangb', 'packard2', 'tressider2', 'clark0', 'clark1'], 3),
        ('lab', 'lab', ['20260519_19' + x for x in ('42', '45', '47', '49', '50', '52')], 6)]
def sel(no, it, k):
    d = no / f'{it}_r{k}'; f = d / 'selected.json'
    rr = f.exists() and json.load(open(f)).get('use') == 'rerun'
    return rr, (no / f'{it}_r{k}_rerun' if rr else d)
out = {}
for name, ds, items, reps in SETS:
    print(f'== {name} ({len(items)} items x {reps})')
    for v, (tag, nas, res) in V.items():
        lat, p90, dr = [], [], []; acc = []
        for k in range(1, reps + 1):
            t = tag if k == 1 else f'{tag}r{k}'; M = []
            for it in items:
                rr, d = sel(nas / ds, it, k); m = json.load(open(d / 'manifest.json'))
                lat.append(m['latency_ms']['median']); p90.append(m['latency_ms']['p90']); dr.append(max(m['dropped_pct'].values()))
                sfx = '_rerun' if rr else ''
                if ds == 'doals':
                    M.append(json.load(open(res / ds / 'doals_d' / f'{t}_{it}{sfx}.json'))['iou_mean'])
                elif ds == 'lab':
                    M.append(json.load(open(res / ds / 'mocap' / it / t / 'metrics.json'))['main'])
                else:
                    M.append(json.load(open(res / ds / 'e3' / f'{t}_{it}{sfx}.json'))['metrics']['full'])
            if ds == 'doals': acc.append(dict(IoU=100 * np.mean(M)))
            else:
                g = sum(x['num_gt'] for x in M); e = sum(x['fp'] + x['fn'] + x['idsw'] for x in M)
                acc.append(dict(MOTA=100 * (1 - e / g), recall=100 * sum(x['tp'] for x in M) / g,
                                prec=100 * sum(x['tp'] for x in M) / max(1, sum(x['tp'] + x['fp'] for x in M)), IDSW=sum(x['idsw'] for x in M)))
        a = {k: [x[k] for x in acc] for k in acc[0]}
        r = dict(runs=len(lat), lat_med=float(np.median(lat)), lat_rng=[min(lat), max(lat)], p90_med=float(np.median(p90)), p90_rng=[min(p90), max(p90)],
                 p90_over=sum(x > 100 for x in p90), drop_max=max(dr), drop_med=float(np.median(dr)), drop_over2=sum(x > 2 for x in dr),
                 acc={k: [float(np.mean(x)), float(min(x)), float(max(x))] for k, x in a.items()})
        out.setdefault(name, {})[v] = r
        print(f"  {v}: runs {r['runs']} lat med {r['lat_med']:.0f} ({r['lat_rng'][0]}-{r['lat_rng'][1]}) p90 med {r['p90_med']:.0f} ({r['p90_rng'][0]}-{r['p90_rng'][1]}) "
              f"p90>100 {r['p90_over']}/{r['runs']} drops med {r['drop_med']:.1f} max {r['drop_max']:.1f} >2%: {r['drop_over2']} | " +
              ' '.join(f'{k} {m:.1f} ({lo:.1f}-{hi:.1f})' for k, (m, lo, hi) in r['acc'].items()))
json.dump(out, open('eval/results/final_v2/v1_v2_compare.json', 'w'), indent=1)
