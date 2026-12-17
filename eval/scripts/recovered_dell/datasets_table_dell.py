#!/usr/bin/env python3
"""A12 (5/12, Dell, laptop request): datasets table on the final splits, from the GT files actually scored (no runs).
Per split: sequences/windows, scans (sensor frames of the window/sequence where the GT json gives them), GT-annotated frames
(distinct stamps in the GT CSV), duration (sum over sequences of last-first annotated stamp), distinct annotated agents and
agent-frames (= GT rows with track_id >= 0) per class group (person / bike / vehicle / other: det_quality.grp), all ranges,
and the 'scored' agent-frames (rows_by_class of the final e3 JSON of SINS S2 r1 = rows kept by the e3 rules: range limit,
hidden/undefined ignored; the same for every method). KITTI = image_02 field of view only (the scored GT file is already cut).
DOALS has no agent GT (per-point dynamic masks, 10 annotated scans per sequence): reported as scans / annotated scans only.
usage: datasets_table_dell.py"""
import json, sys
from pathlib import Path
import numpy as np
import pandas as pd

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'eval/scripts/analysis'))
from det_quality import grp                                    # noqa: E402

N = Path('/mnt/konstanz/datasets_SINS/derived')
R = REPO / 'eval/results/final_v2'
OUT = R / 'dell_5dec'
OUT.mkdir(parents=True, exist_ok=True)

SETS = {
    'CODa dev (0/10/16)': dict(files=[(f'coda{w}' if w[0] != 'w' else f'coda0_{w}', N / 'coda_windows') for w in 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split()],
                               e3=lambda c: R / 'coda/e3' / f"S2_{c[4:].replace('0_', '', 1) if c.startswith('coda0_') else c[4:]}.json", rng=20.0),
    'CODa 11/12': dict(files=[(f'coda{w}', N / 'coda_windows') for w in '11_w1 11_w2 11_w3 12_w1 12_w2 12_w3'.split()],
                       e3=lambda c: R / 'coda/e3' / f'S2_{c[4:]}.json', rng=20.0),
    'CODa unseen (2/3/18)': dict(files=[(f'coda{w}', N / 'coda_windows') for w in '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()],
                                 e3=lambda c: R / 'coda_new/e3' / f'S2_{c[4:]}.json', rng=20.0),
    'KITTI tracking (21 seqs)': dict(files=[(f'{i:04d}', N / 'final_inputs/kitti') for i in range(21)], e3=lambda c: R / 'kitti/e3' / f'S2_{c}.json', rng=40.0),
    'JRDB (6 seqs)': dict(files=[(s, N / 'final_inputs/jrdb') for s in 'clark0 clark1 forbes huangb packard2 tressider2'.split()],
                          e3=lambda c: R / 'jrdb/e3' / f'S2_{c}.json', rng=15.0),
}


def classes_rows(df):
    out = {}
    for g in ('person', 'bike', 'vehicle', 'other'):
        s = df[df['class'].map(grp) == g]
        out[g] = dict(agents=int(s['track_id'].nunique()), agent_frames=int(len(s)))
    return out


def scored(path):
    if not Path(path).exists():
        return None
    rb = json.load(open(path))['gt']['rows_by_class']
    o = {'person': 0, 'bike': 0, 'vehicle': 0, 'other': 0}
    for c, n in rb.items():
        o[grp(c)] += n
    return o


def add(a, b):
    return {k: a.get(k, 0) + b.get(k, 0) for k in set(a) | set(b)}


res = {}
for name, S in SETS.items():
    tot = dict(sequences=0, scans=0, annotated_frames=0, duration_s=0.0)
    cl = {g: dict(agents=0, agent_frames=0) for g in ('person', 'bike', 'vehicle', 'other')}
    sc = {g: 0 for g in ('person', 'bike', 'vehicle', 'other')}
    missing = []
    for c, d in S['files']:
        gtf = d / f'{c}_gt.csv'
        if not gtf.exists():
            missing.append(c)
            continue
        g = pd.read_csv(gtf, keep_default_na=False)
        g = g[pd.to_numeric(g['track_id'], errors='coerce') >= 0]
        meta = json.load(open(d / f'{c}_gt.json'))
        tot['sequences'] += 1
        tot['annotated_frames'] += int(g['t_ns'].nunique())
        t = np.sort(g['t_ns'].astype('int64').unique())
        tot['duration_s'] += float((t[-1] - t[0]) / 1e9) if len(t) > 1 else 0.0
        if 'first' in meta:
            tot['scans'] += meta['last'] - meta['first'] + 1
        elif 'frames' in meta:
            tot['scans'] += meta['frames']
        for k, v in classes_rows(g).items():
            for kk in v:
                cl[k][kk] += v[kk]          # agents: ids are unique per sequence, summed over sequences
        s = scored(S['e3'](c))
        if s:
            sc = add(sc, s)
    tot['duration_s'] = round(tot['duration_s'], 1)
    res[name] = dict(**tot, classes=cl, scored_agent_frames=sc, range_m=S['rng'], missing=missing)

# DOALS: no agent GT
dl = dict(sequences=0, scans=0, annotated_scans=0)
for f in sorted((N / 'final_inputs/doals').glob('*_doals_gt.json')):
    j = json.load(open(f))
    dl['sequences'] += 1; dl['scans'] += j['scans']; dl['annotated_scans'] += len(j['annotated'])
res['DOALS (8 seqs)'] = dict(**dl, note='per-point dynamic masks on annotated scans, no agent tracks')

# lab (mocap GT in the mocap frame, final_v2/lab/mocap/<seq>/gt/tracks.csv)
lab = dict(sequences=0, annotated_frames=0, duration_s=0.0, classes={g: dict(agents=0, agent_frames=0) for g in ('person', 'bike', 'vehicle', 'other')})
for f in sorted((R / 'lab/mocap').glob('*/gt/tracks.csv')):
    g = pd.read_csv(f)
    lab['sequences'] += 1
    t = np.sort(g['t_ns'].unique())
    lab['annotated_frames'] += len(t)
    lab['duration_s'] += (t[-1] - t[0]) / 1e9
    for k, v in classes_rows(g).items():
        for kk in v:
            lab['classes'][k][kk] += v[kk]
lab['duration_s'] = round(lab['duration_s'], 1)
res['Lab (mocap)'] = lab
json.dump(res, open(OUT / 'datasets_table.json', 'w'), indent=1)

L = ['A12 datasets table (GT files actually scored; agents = distinct GT track ids summed over sequences; agent-frames = GT rows with track_id>=0, all ranges;',
     'scored = rows kept by the e3 rules at the dataset range limit, from the S2 e3 JSONs)\n',
     f"{'dataset':26s} {'seqs':>4s} {'scans':>7s} {'annot.fr':>8s} {'dur[s]':>8s} | {'person ag/fr':>14s} {'bike ag/fr':>14s} {'vehicle ag/fr':>15s} {'other ag/fr':>13s} | scored fr person/bike/vehicle/other"]
for n, o in res.items():
    if 'classes' not in o:
        L.append(f"{n:26s} {o['sequences']:4d} {o['scans']:7d} {o['annotated_scans']:8d} {'-':>8s} | {o['note']}")
        continue
    c = o['classes']
    f = lambda g: f"{c[g]['agents']}/{c[g]['agent_frames']}"
    s = o.get('scored_agent_frames')
    L.append(f"{n:26s} {o['sequences']:4d} {o.get('scans', 0):7d} {o['annotated_frames']:8d} {o['duration_s']:8.1f} | {f('person'):>14s} {f('bike'):>14s} {f('vehicle'):>15s} {f('other'):>13s} | "
             + ('/'.join(str(s[g]) for g in ('person', 'bike', 'vehicle', 'other')) if s and any(s.values()) else '-')
             + (f"  MISSING {o['missing']}" if o.get('missing') else ''))
(OUT / 'datasets_table.txt').write_text('\n'.join(L) + '\n')
print('\n'.join(L))
