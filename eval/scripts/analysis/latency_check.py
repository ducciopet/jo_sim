#!/usr/bin/env python3
"""Latency of the 9 CODa runs on the LOQ + the repeated 3_w2 (23/12/2026), analysis only, no run.
Same definition as bags/replay/lat_tracks.py (recorded sim time - header stamp of /sins/tracker/tracks, plus the clock offset
taken from the 'scan age at processing start' lines of det.log), with the per-scan distribution and the detector cost, to show
the effect of the step of the simulated clock.  usage: latency_check.py <derived folder> <out.txt>"""
import re, sys, statistics as st
from collections import Counter
from pathlib import Path
import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

D = Path(sys.argv[1])
W = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split()
runs = [(w, D / 'sins_latency_laptop/coda_new' / f'{w}_r1') for w in W]
runs.append(('3_w2 repeated', D / 'sins_rerun_deadstereo_23dec/latency/3_w2_r1'))
out = ['run | n | median | p90 | max | share of scans > 100 ms | clock offset | detector ms/scan median, p90 (samples in det.log) | '
       'scans per latency bin of 25 ms (centre: %)']
for w, d in runs:
    logs = next(d.glob('*_logs')); bag = next(d.glob('*/*.mcap')); L = []
    with open(bag, 'rb') as f:
        for _, _, msg, m in make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages(topics=['/sins/tracker/tracks']):
            s = m.header.stamp; L.append((msg.log_time - s.sec * 10**9 - s.nanosec) / 1e6)
    t = (logs / 'det.log').read_text(errors='ignore')
    ages = [float(x) for x in re.findall(r'scan age at processing start (-?[\d.]+) ms', t)]
    off = -min(0.0, st.median(ages)) if ages else 0.0
    C = sorted(x + off for x in L)
    det = [float(x) for x in re.findall(r'dbscan \|.*?\) ([\d.]+)ms \|', t)]
    b = Counter(int(round(x / 25)) * 25 for x in C)
    out.append(f"{w} | {len(C)} | {st.median(C):.1f} | {C[int(.9*len(C))]:.1f} | {C[-1]:.1f} | {100*np.mean(np.array(C) > 100):.1f}% | +{off:.1f} | "
               f"{np.median(det):.1f}, {np.percentile(det, 90):.1f} ({len(det)}) | " + ', '.join(f'{k}: {100*v/len(C):.0f}' for k, v in sorted(b.items())))
Path(sys.argv[2]).write_text('\n'.join(out) + '\n'); print('\n'.join(out))
