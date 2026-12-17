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


def pdprev_verdicts():
    """06 l.25 'Scoring also the still agents outside the camera view (previously observable) lowers the MOTA of every
    method (SINS 55.6 -> 44.5; trackers trained on CODa 53.8-65.7 -> 45.0-53.7) and changes none of the paired
    comparisons': pooled MOTA and make_final_tables.verdict, view e3 vs pdprev, all frames, CODa 2/3/18 (9 windows).
    SINS S2/S2r2/S2r3: jo_sim eval/results/final_v2/coda_new/{e3,pdprev}; baselines: NAS eval_final/coda_new/{e3,pdprev}."""
    import sys; sys.path.insert(0, str(R / 'eval/scripts/analysis'))
    import make_final_tables as T
    W = ['2_w1', '2_w2', '2_w3', '2_w4', '3_w1', '3_w2', '18_w1', '18_w2', '18_w3']
    Wb = ['coda' + w for w in W]
    S = R / 'eval/results/final_v2/coda_new'; B = Path('/mnt/nas-imperatore/datasets_SINS/derived/baselines_ext/eval_final/coda_new')
    out = {}
    for view in ('e3', 'pdprev'):
        a = T.pooled(S / view, ['S2', 'S2r2', 'S2r3'], W)
        out[f'SINS_{view}_mota'] = float(np.mean([r['mota'] for r in a]))
        for tag in ('EMMC', 'EM', 'ST', 'CPZ10', 'DFM', 'DBXF', 'MDETF'):
            b = T.pooled(B / view, [tag], Wb)
            if not b: continue
            v = T.verdict(a, b, W)
            out[f'{tag}_{view}_mota'] = b[0]['mota']; out[f'{tag}_{view}_wins'] = v['wins']; out[f'{tag}_{view}_psign'] = v['p_sign']
            out[f'{tag}_{view}_verdict'] = {'migliore': 1, 'comparabile': 0, 'peggiore': -1}[v['verdict']]
    return out


def doals_precision_recall():
    """06 l.108 'SINS matches the point precision of Dynablox (97.4 against 96.9%) but recalls 62.0% against 85.3%':
    per-scan point P and R, mean over the 10 scans of a seq, then over the 8 seqs, then over reps (the scanmean pooling of
    the table, doals_pooling.py). SINS: final_v2/doals/doals_d/{S2,S2r2,S2r3}_<seq>.json scans tp/fp/fn;
    Dynablox: NAS baselines_ext/dynablox/doals/rep{1,2,3}/<seq>/scores.csv point_TP/FP/FN."""
    import sys; sys.path.insert(0, str(R / 'eval/scripts/analysis'))
    import csv, os; cwd = os.getcwd(); os.chdir(R)
    src = open(R / 'eval/scripts/analysis/doals_pooling.py').read().split('M = {')[0]
    g = {}; exec(src, g); os.chdir(cwd)
    def pr(reps):
        P, Rc = [], []
        for Rr in reps:
            A = {q: np.array(Rr[q], float) for q in g['SEQ']}
            P.append(np.mean([np.mean([t / (t + f) if t + f else np.nan for t, f, _ in A[q]]) for q in g['SEQ']]))
            Rc.append(np.mean([np.mean([t / (t + n) if t + n else np.nan for t, _, n in A[q]]) for q in g['SEQ']]))
        return 100 * np.mean(P), 100 * np.mean(Rc)
    os.chdir(R)
    sp, sr = pr([g['sins'](t) for t in ('S2', 'S2r2', 'S2r3')]); dp, dr = pr([g['dynablox'](k) for k in (1, 2, 3)])
    os.chdir(cwd)
    return dict(SINS_P=sp, SINS_R=sr, Dynablox_P=dp, Dynablox_R=dr)


def jrdb_table(level='merged'):
    """06 tab:res-jrdb: per rep, sums over the 6 JRDB seqs of the per-file coda_eval metrics (level 'merged' as the CODa
    tables of make_final_tables.load), then MOTA, recall, precision, IDF1, IDSW; reported per rep and as the mean of reps.
    SINS final_v2/jrdb/e3/{S2,S2r2,S2r3}_<seq>.json; Dynablox / M-detector laptop_baselines/jrdb/<m>{F,F2,F3}_<seq>.json."""
    SEQ = 'clark0 clark1 forbes huangb packard2 tressider2'.split()
    arms = {'SINS': [f'eval/results/final_v2/jrdb/e3/{t}_' + '{s}.json' for t in ('S2', 'S2r2', 'S2r3')],
            'Dynablox': [f'eval/results/laptop_baselines/jrdb/dynablox{t}_' + '{s}.json' for t in ('F', 'F2', 'F3')],
            'M-detector': [f'eval/results/laptop_baselines/jrdb/mdetector{t}_' + '{s}.json' for t in ('F', 'F2', 'F3')]}
    out = {}
    for a, pats in arms.items():
        reps = []
        for pat in pats:
            ms = [json.load(open(R / pat.format(s=q)))['metrics'][level] for q in SEQ]
            c = {k: sum(m[k] for m in ms) for k in ('fp', 'fn', 'idsw', 'num_gt', 'idtp', 'num_pred')}
            tp = c['num_gt'] - c['fn']
            reps.append(dict(MOTA=100 * (1 - (c['fp'] + c['fn'] + c['idsw']) / c['num_gt']), recall=100 * tp / c['num_gt'],
                             precision=100 * tp / (tp + c['fp']), IDF1=200 * c['idtp'] / (c['num_gt'] + c['num_pred']), IDSW=c['idsw']))
        for k in reps[0]:
            for i, r in enumerate(reps): out[f'{a}_{k}_rep{i+1}'] = r[k]
            out[f'{a}_{k}_MEAN'] = float(np.mean([r[k] for r in reps]))
    return out


if __name__ == '__main__':
    import sys
    for name in (sys.argv[1:] or [k for k, v in dict(globals()).items() if callable(v) and v.__module__ == '__main__']):
        print(name, {k: round(float(v), 2) for k, v in globals()[name]().items()})
