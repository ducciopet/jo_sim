#!/usr/bin/env python3
"""KITTI 30 m crop test (chain_c30, 29-30/11, paper-v2 binary): kitti_tracking_v2c30 (KC) vs kitti_tracking_v2 (KV / final S2).
Per selected run: latency median/p90, drops (manifest), preprocessing scan / dbscan lidar stage / tracker tick ms (det.log windows),
e3 camera-only at 40 m (run_final scores) and at 25 m (rescored here, same args but --range 25).
Comparisons: dense 7 seqs KC vs KV, 3 alternated reps; REST 14 seqs KC r1 vs the paper-v2 final S2 r1.
usage: c30_compare.py [--no-rescore]"""
import json, re, sys, subprocess, numpy as np
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
NAS = Path('/mnt/nas-imperatore/datasets_SINS/derived'); IN = NAS / 'final_inputs/kitti'; R = Path('eval/results/dev/c30')
D = '0018 0009 0008 0004 0007 0019 0020'.split(); REST = '0000 0001 0002 0003 0005 0006 0010 0011 0012 0013 0014 0015 0016 0017'.split()
ARM = {'KV': (NAS / 'sins_final_v2/dev/c30/V', R / 'V', R / 'V/e3'), 'KC': (NAS / 'sins_final_v2/dev/c30/C', R / 'C', R / 'C/e3'),
       'S2': (NAS / 'sins_final_v2/kitti', R / 'S2', Path('eval/results/final_v2/kitti/e3'))}
PY = str(Path.home() / '.venvs/sins_eval/bin/python')

def runs(arm, items, reps):
    no, res, e40 = ARM[arm]; out = []
    for k in reps:
        t = arm if k == 1 else f'{arm}r{k}'
        for it in items:
            f = no / f'{it}_r{k}/selected.json'; rr = f.exists() and json.load(open(f)).get('use') == 'rerun'
            sfx = '_rerun' if rr else ''; d = no / f'{it}_r{k}{sfx}'
            out.append(dict(arm=arm, it=it, k=k, t=t, sfx=sfx, dir=d, run=d / f'{t}_v2_kitti_{it}', e40=e40 / f'{t}_{it}{sfx}.json',
                            e25=res / 'e3_r25' / f'{t}_{it}{sfx}.json'))
    return out

def rescore(r):
    if r['e25'].exists(): return
    r['e25'].parent.mkdir(parents=True, exist_ok=True); it = r['it']
    subprocess.run([PY, 'eval/coda_eval.py', '--ignore-undefined', '--run', str(r['run']), '--gt', str(IN / f'{it}_gt.csv'),
                    '--odom', str(IN / f'{it}_odom'), '--camera-only', '--cam-json', str(IN / f'{it}_cam.json'), '--range', '25',
                    '--out', str(r['e25'])], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

def stats(r):
    m = json.load(open(r['dir'] / 'manifest.json'))
    log = open(r['run'].parent / f"{r['run'].name}_logs/det.log", errors='ignore').read()
    f = lambda rx: [float(x) for x in re.findall(rx, log)]
    tt = re.findall(r'tick timing \(median/max of 50, ms\): prep ([\d.]+)/[\d.]+ assoc ([\d.]+)/[\d.]+ fallback ([\d.]+)/[\d.]+ '
                    r'matched ([\d.]+)/[\d.]+ spawn ([\d.]+)/[\d.]+ publish ([\d.]+)/[\d.]+', log)
    return dict(lat=m['latency_ms']['median'], p90=m['latency_ms']['p90'], drop=max(m['dropped_pct'].values()), prof=m['profile'],
                pre=f(r'\| scan ([\d.]+) ms'), dbs=f(r'lidar: pts=[\d.]+ clusters=[\d.]+ boxes=[\d.]+ \(.*?\) ([\d.]+)ms'),
                tick=[sum(map(float, a)) for a in tt], e40=json.load(open(r['e40']))['metrics']['full'],
                e25=json.load(open(r['e25']))['metrics']['full'])

def pool(M):
    g = sum(x['num_gt'] for x in M); tp = sum(x['tp'] for x in M)
    return dict(MOTA=100 * (1 - sum(x['fp'] + x['fn'] + x['idsw'] for x in M) / g), recall=100 * tp / g,
                prec=100 * tp / max(1, tp + sum(x['fp'] for x in M)), IDSW=sum(x['idsw'] for x in M), gt=g)

def summ(S):
    md = lambda key: float(np.median([v for s in S for v in s[key]])) if any(s[key] for s in S) else None
    return dict(runs=len(S), lat_med=float(np.median([s['lat'] for s in S])), p90_med=float(np.median([s['p90'] for s in S])),
                p90_over=sum(s['p90'] > 100 for s in S), drop_max=max(s['drop'] for s in S), drop_over2=sum(s['drop'] > 2 for s in S),
                pre_ms=md('pre'), dbscan_ms=md('dbs'), tick_ms=md('tick'), profiles=sorted({s['prof'] for s in S}))

groups = {'dense7': {a: runs(a, D, (1, 2, 3)) for a in ('KV', 'KC')}, 'rest14': {'S2': runs('S2', REST, (1,)), 'KC': runs('KC', REST, (1,))}}
allr = [r for g in groups.values() for L in g.values() for r in L]
if '--no-rescore' not in sys.argv:
    with ThreadPoolExecutor(6) as ex: list(ex.map(rescore, allr))
out = {}
for gname, g in groups.items():
    print(f'== {gname}')
    for arm, L in g.items():
        S = [stats(r) for r in L]; s = summ(S)
        for rng in ('e40', 'e25'):
            per = [pool([x[rng] for x, r in zip(S, L) if r['k'] == k]) for k in sorted({r['k'] for r in L})]
            s[rng] = {m: [float(np.mean([p[m] for p in per])), float(min(p[m] for p in per)), float(max(p[m] for p in per))] for m in per[0]}
        s['per_seq_mota40'] = {it: float(np.mean([100 * x['e40']['mota'] for x, r in zip(S, L) if r['it'] == it])) for it in dict.fromkeys(r['it'] for r in L)}
        s['per_seq_mota25'] = {it: float(np.mean([100 * x['e25']['mota'] for x, r in zip(S, L) if r['it'] == it])) for it in dict.fromkeys(r['it'] for r in L)}
        out.setdefault(gname, {})[arm] = s
        print(f"  {arm}: runs {s['runs']} lat med {s['lat_med']:.0f} p90 med {s['p90_med']:.0f} p90>100 {s['p90_over']}/{s['runs']} "
              f"drops max {s['drop_max']:.1f} >2%: {s['drop_over2']} | pre {s['pre_ms']} dbscan {s['dbscan_ms']} tick {s['tick_ms']} ms | {s['profiles']}")
        for rng in ('e40', 'e25'):
            print(f'     {rng}: ' + ' '.join(f'{m} {v[0]:.1f} ({v[1]:.1f}-{v[2]:.1f})' for m, v in s[rng].items()))
    a, b = list(g)
    for rng in ('25', '40'):
        w = sum(g2 > g1 for g1, g2 in zip(out[gname][a][f'per_seq_mota{rng}'].values(), out[gname][b][f'per_seq_mota{rng}'].values()))
        print(f'  per-seq MOTA@{rng} {b} > {a}: {w}/{len(g[a]) // (3 if gname == "dense7" else 1)}')
        out[gname][f'wins_{b}_over_{a}_{rng}'] = w
json.dump(out, open(R / 'c30_compare.json', 'w'), indent=1)
