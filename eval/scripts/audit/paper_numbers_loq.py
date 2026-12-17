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


def ignorebox_baselines():
    """S1 l.52 'changes the scores of the baselines by at most X': pooled MOTA (sum of errors / sum of GT over the 9
    CODa 2/3/18 windows) per baseline run, view e3 vs e3ib (--ignore-box), all frames and testing frames; max |change|.
    Source: NAS derived/baselines_ext/eval_final/coda_new/{e3,e3ib}[/test]/<run>_coda*.json, metrics.full."""
    E = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_ext/eval_final/coda_new')
    def pooled(d, run):
        fs = sorted(glob.glob(str(d / f'{run}_coda*.json')))
        if len(fs) != 9: return None
        m = [json.load(open(f))['metrics']['full'] for f in fs]
        err = sum(x['fn'] + x['fp'] + x['idsw'] for x in m); gt = sum(x['num_gt'] for x in m)
        return 100 * (1 - err / gt)
    out = {}
    for sub in ('', 'test'):
        runs = sorted({Path(f).name.split('_coda')[0] for f in glob.glob(str(E / 'e3' / sub / '*_coda*.json'))})
        for r in runs:
            a, b = pooled(E / 'e3' / sub, r), pooled(E / 'e3ib' / sub, r)
            if a is not None and b is not None: out[f'{r}{"_test" if sub else ""}'] = b - a
    out['MAX_ABS'] = max(abs(v) for v in out.values())
    return out


if __name__ == '__main__':
    import sys
    for name in (sys.argv[1:] or [k for k, v in dict(globals()).items() if callable(v) and v.__module__ == '__main__']):
        print(name, {k: round(float(v), 2) for k, v in globals()[name]().items()})
