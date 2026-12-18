#!/usr/bin/env python3
"""The tracker runners rebuild t_ns from float seconds (round(t * 1e9)), which can differ from the LiDAR stamp by some hundred ns: put the exact scan stamps back (nearest, must be < 1 us) and check
that every scan of the input json is present in the output.
usage: snap_stamps.py <input json> <runner csv> <out csv>"""
import csv
import json
import sys

import numpy as np

t = np.array([f['t_ns'] for f in json.load(open(sys.argv[1]))['frames']], np.int64)
rows = list(csv.reader(open(sys.argv[2])))
head, body = rows[0], rows[1:]
assert head[0] == 't_ns'
worst, seen = 0, set()
for r in body:
    v = int(r[0])
    i = int(np.argmin(np.abs(t - v)))
    d = abs(int(t[i]) - v)
    assert d < 1000, ('stamp without scan', v, d)
    worst = max(worst, d)
    r[0] = str(int(t[i]))
    seen.add(int(t[i]))
assert len(seen) == len(t), ('scans missing in output', len(seen), len(t))
with open(sys.argv[3], 'w', newline='') as fh:
    w = csv.writer(fh)
    w.writerow(head)
    w.writerows(body)
print(f'{sys.argv[3]}: {len(body)} rows, {sum(1 for r in body if r[1] != "-1")} track rows, {len(t)} scans, largest stamp correction {worst} ns')
