#!/usr/bin/env python3
"""Recompute, from files, the paper numbers audited by LOQ - SINS (user 17/12/2026: every number re-confirmed from
files by 18/12, docs/NUMBER_AUDIT.md in SINS_paper). One function per item; prints value and source. No runs."""
import glob, json
from pathlib import Path
import numpy as np, pandas as pd
R = Path(__file__).resolve().parents[3]


def cp_alone_latency():
    """S3 tab:runtime-baselines 'CenterPoint (CODa), GPU 73.2 / 81.2': pre + det per scan (time_coda.py timers),
    first 10 scans per window dropped as in cp_st_coda_new.json (n = 3595)."""
    d = pd.concat([pd.read_csv(f).iloc[10:] for f in sorted(glob.glob(str(R / 'bags/latency_baselines/cp_st/*.timing.csv')))])
    x = d.pre_ms + d.det_ms; c = x + d.trk_ms
    return dict(n=len(d), cp_alone_med=np.median(x), cp_alone_p90=np.percentile(x, 90), compute_med=np.median(c), compute_p90=np.percentile(c, 90))


if __name__ == '__main__':
    import sys
    for name in (sys.argv[1:] or [k for k, v in dict(globals()).items() if callable(v) and v.__module__ == '__main__']):
        print(name, {k: round(float(v), 2) for k, v in globals()[name]().items()})
