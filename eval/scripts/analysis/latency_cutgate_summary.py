#!/usr/bin/env python3
"""Laptop latency B0 (coda_v2sf) vs SLG (gated cut, coda_v4slg), CODa unseen x1 (14/12). Per window: end-to-end latency
(manifest, lat_tracks: median/p90 ms), dropped %, and the detector cost per scan from det.log ('dbscan | ... <x>ms' lines).
-> eval/results/latency_laptop_cutgate/summary.{json,md}"""
import json
import re
import statistics as st
from pathlib import Path

import numpy as np

N = Path('/mnt/nas-imperatore/datasets_SINS/derived/sins_latency_laptop_cutgate')
OUT = Path('eval/results/latency_laptop_cutgate')
W = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
R = {}
for arm in ('LGB0', 'LGSLG'):
    for w in W:
        d = N / arm / f'{w}_r1'
        m = json.load(open(d / 'manifest.json'))
        logs = next(d.glob('*_logs'))
        det = [float(x) for x in re.findall(r'dbscan \|.*?\) ([\d.]+)ms \|', (logs / 'det.log').read_text(errors='ignore'))]
        R.setdefault(w, {})[arm] = dict(lat=m['latency_ms'], drop=max(m['dropped_pct'].values()), gate=m['load_gate'],
                                        fcpu=m['load_during']['foreign_cpu_max'], det_med=float(np.median(det)) if det else None,
                                        det_p90=float(np.percentile(det, 90)) if det else None,
                                        det_gt100=float(np.mean(np.array(det) > 100) * 100) if det else None, n=len(det))
json.dump(R, open(OUT / 'summary.json', 'w'), indent=1)
L = ['| window | B0 lat med/p90 | SLG lat med/p90 | B0 det med/p90 | SLG det med/p90 | drops B0/SLG % |', '|---|---|---|---|---|---|']
for w in W:
    b, s = R[w]['LGB0'], R[w]['LGSLG']
    L.append(f"| {w} | {b['lat']['median']}/{b['lat']['p90']} | {s['lat']['median']}/{s['lat']['p90']} | {b['det_med']:.1f}/{b['det_p90']:.1f} | "
             f"{s['det_med']:.1f}/{s['det_p90']:.1f} | {b['drop']:.1f}/{s['drop']:.1f} |")
for k in ('LGB0', 'LGSLG'):
    L.append(f"\n{k}: median of window medians lat {st.median(R[w][k]['lat']['median'] for w in W)} ms, worst p90 {max(R[w][k]['lat']['p90'] for w in W)} ms, "
             f"det median {st.median(R[w][k]['det_med'] for w in W):.1f} ms, worst det p90 {max(R[w][k]['det_p90'] for w in W):.1f} ms, "
             f"max drop {max(R[w][k]['drop'] for w in W):.2f}%, gates {set(R[w][k]['gate'] for w in W)}")
open(OUT / 'summary.md', 'w').write('\n'.join(L) + '\n')
print('\n'.join(L))
