#!/usr/bin/env python3
"""Latency of the published output per run: recorder log time (sim clock) minus stamp of /perception/tracked_dynamic_obstacles, within [0, T) s of the first stamp and after.
Comparison between arms only: the step of the simulated clock is not corrected. usage (evaluation container): output_latency.py <T s> <run> ..."""
import sys, numpy as np; from pathlib import Path; import rosbag2_py as rb
import struct  # the message opens with its Header: stamp read straight from the bytes
T = float(sys.argv[1]); A = {}
for r in map(Path, sys.argv[2:]):
    L = []
    q = rb.SequentialReader(); q.open(rb.StorageOptions(uri=str(r), storage_id='mcap'), rb.ConverterOptions('', '')); q.set_filter(rb.StorageFilter(topics=['/perception/tracked_dynamic_obstacles']))
    while q.has_next():
        _, d, lt = q.read_next(); s, ns = struct.unpack_from('<iI', d, 4); t = s * 10**9 + ns; L.append((t, (lt - t) / 1e6))
    L = np.array(L, float); e = (L[:, 0] - L[0, 0]) / 1e9 < T; f = lambda q: f'n {len(q)} median {np.median(q):.1f} p99 {np.percentile(q, 99):.1f} max {q.max():.1f} ms'
    print(r.name, '| before:', f(L[e, 1]), '| after:', f(L[~e, 1])); A.setdefault(r.name.split('_')[0][:-1], []).append(L[e, 1])
for a, v in A.items(): q = np.concatenate(v); print(a, 'pooled before:', f(q))
