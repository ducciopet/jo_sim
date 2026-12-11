#!/usr/bin/env python3
"""Pre-submission review item 1 (11/12): per-state table on CODa unseen (9 windows), SINS v2 (S2 x3) and every baseline.
Pure analysis of the existing paper-v2 state-view JSONs (coda_eval --state-buffer 0.5; baselines --baseline-state debounced in
'state', raw in 'state_raw'), summed over the 9 windows, mean over reps:
  D / PD precision, recall, F1  as make_final_tables.state_f1: precision on matched pairs with that label, recall over all GT
                                rows of that state (misses count), F1 = 2 TP / (GT rows + matched predictions with the label)
  still_found   share of GT-PD rows matched by a prediction under ANY label (1 - missed share)
  falseD_min    false D reports per minute: unmatched predictions labelled D (fp_by_state) + D labels on GT-PD rows, over
                the scored frames (num_frames / 10 Hz / 60)
-> eval/results/final_v2/review/coda_state_table.{json,md}"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import coda_pd_views as C   # noqa: E402
D, PD, MISS = 'dynamic', 'potentially_dynamic', 'missed'
M = {'SINS': ['S2', 'S2r2', 'S2r3'], 'EMMC': ['EMMC'], 'EagerMOT': ['EM'], 'CP(CODa)+ST': ['ST'], 'DFM': ['DFM'],
     'CP10+ST': ['CPZ10'], 'CP1+ST': ['CPZ1'], 'Dynablox': ['DBXF', 'DBXF2', 'DBXF3'], 'M-detector': ['MDETF', 'MDETF2', 'MDETF3'],
     'LV-DOT': ['LVDOTF', 'LVDOTF2', 'LVDOTF3']}


def one(view, tag):
    Cf, fpD, nfr = {}, 0, 0
    for w in C.WS:
        f = C.jpath(view, tag, w) if not tag.startswith('S2') or view == 'state' else C.jpath('state', tag, w)
        if not Path(f).exists(): return None
        m = json.load(open(f))['metrics']['full']
        for g, row in m['confusion'].items():
            for p, n in row.items(): Cf[(g, p)] = Cf.get((g, p), 0) + n
        fpD += m['fp_by_state'].get(D, 0); nfr += m['num_frames']
    r = {}
    for s in (D, PD):
        tp = Cf.get((s, s), 0); row = sum(n for (g, _), n in Cf.items() if g == s); col = sum(n for (_, p), n in Cf.items() if p == s)
        pr, rc = (100 * tp / col if col else np.nan), (100 * tp / row if row else np.nan)
        r[s] = dict(P=pr, R=rc, F1=100 * 2 * tp / (row + col) if row + col else np.nan, gt=row)
    pdrow = sum(n for (g, _), n in Cf.items() if g == PD)
    r['still_found'] = 100 * (1 - Cf.get((PD, MISS), 0) / pdrow) if pdrow else np.nan
    r['falseD_min'] = (fpD + Cf.get((PD, D), 0)) / (nfr / 10 / 60)
    return r


def mean(rs):
    rs = [r for r in rs if r]
    if not rs: return None
    out = {s: {k: float(np.nanmean([r[s][k] for r in rs])) for k in rs[0][s]} for s in (D, PD)}
    out.update({k: float(np.nanmean([r[k] for r in rs])) for k in ('still_found', 'falseD_min')}, reps=len(rs))
    return out


if __name__ == '__main__':
    res = {n: {v: mean([one(v, t) for t in tags]) for v in ('state', 'state_raw')} for n, tags in M.items()}
    C.OUT.mkdir(parents=True, exist_ok=True)
    json.dump(res, open(C.OUT / 'coda_state_table.json', 'w'), indent=1)
    L = ['| Method (conversion) | D P / R / F1 | PD P / R / F1 | still found any label % | false D /min |', '|---|---|---|---|---|']
    for n, rv in res.items():
        for v, r in rv.items():
            if not r or (n == 'SINS' and v == 'state_raw'): continue
            L.append(f"| {n} ({'own' if n == 'SINS' else ('debounced' if v == 'state' else 'raw')}) | "
                     f"{r[D]['P']:.1f} / {r[D]['R']:.1f} / {r[D]['F1']:.1f} | {r[PD]['P']:.1f} / {r[PD]['R']:.1f} / {r[PD]['F1']:.1f} | "
                     f"{r['still_found']:.1f} | {r['falseD_min']:.1f} |")
    s = res['SINS']['state']
    L.append(f"GT rows per run: D {s[D]['gt']:.0f}, PD {s[PD]['gt']:.0f}")
    (C.OUT / 'coda_state_table.md').write_text('\n'.join(L) + '\n')
    print('\n'.join(L))
