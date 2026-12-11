#!/usr/bin/env python3
"""Pre-submission review item 3 (11/12): does the CODa MOTA table depend on ignoring still agents outside the camera FOV?
Pure re-scoring of the frozen paper-v2 outputs (SINS S2 x3 + every baseline of tab:res-coda, 9 unseen windows) with the
same coda_eval.py and the same per-window config as the e3 JSONs, in three views:
  e3      the paper view: still (PD) GT agents outside the camera FOV are ignore regions (existing JSONs, read back)
  pdprev  + still agents outside the FOV scored if previously observable (in FOV before, or moved before) (existing JSONs)
  all360  --pd-everywhere: every still agent scored at 360 deg (NEW, written to eval/results/final_v2/review/all360/)
Pooled over the 9 windows from the 'merged' metrics (sum of TP/FP/FN/IDSW/GT), mean over the method's reps.
-> eval/results/final_v2/review/coda_pd_views.json + .md"""
import json, os, subprocess, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
REPO = Path(__file__).resolve().parents[3]
NR = '/mnt/nas-imperatore/datasets_SINS'
EB = Path(NR) / 'derived/baselines_ext/eval_final/coda_new'
FS = REPO / 'eval/results/final_v2/coda_new'
OUT = REPO / 'eval/results/final_v2/review'
WS = ['2_w1', '2_w2', '2_w3', '2_w4', '3_w1', '3_w2', '18_w1', '18_w2', '18_w3']
M = {'SINS': ['S2', 'S2r2', 'S2r3'], 'EMMC': ['EMMC'], 'EagerMOT': ['EM'], 'CP(CODa)+ST': ['ST'], 'DFM': ['DFM'],
     'CP10+ST': ['CPZ10'], 'CP1+ST': ['CPZ1'], 'Dynablox': ['DBXF', 'DBXF2', 'DBXF3'], 'M-detector': ['MDETF', 'MDETF2', 'MDETF3'],
     'LV-DOT': ['LVDOTF', 'LVDOTF2', 'LVDOTF3']}


def jpath(view, tag, w):
    if tag.startswith('S2'):
        return FS / view / f'{tag}_{w}.json'
    return EB / view / f'{tag}_coda{w}.json'


def fix(p):
    if p is None: return None
    p = str(p).replace('/mnt/konstanz/datasets_SINS', NR)
    if p.startswith('bags/final_scratch/coda_new/'):
        n = p.split('/')[-1]
        if '_v2_' in n:   # SINS run: S2[rK]_v2_coda<w>
            tag, w = n.split('_v2_coda')
            k = 1 if tag == 'S2' else int(tag[-1])
            return f'{NR}/derived/sins_final_v2/coda_new/{w}_r{k}/{n}'
        return f'{NR}/derived/coda_windows/{n}'
    return p


def all360(job):
    tag, w = job
    out = OUT / 'all360' / f'{tag}_{w}.json'
    if out.exists(): return str(out)
    c = json.load(open(jpath('e3', tag, w)))['config']
    c.update(pd_everywhere=True, out=str(out))
    cmd = [sys.executable, str(REPO / 'eval/coda_eval.py')]
    for k, v in c.items():
        if v is None or v is False: continue
        v = fix(v) if isinstance(v, str) else v
        flag = '--' + k.replace('_', '-')
        cmd += [flag] if v is True else [flag, str(v)]
    r = subprocess.run(cmd, capture_output=True, text=True, cwd=REPO)
    if r.returncode: return f'FAIL {tag} {w}: {r.stderr[-400:]}'
    return str(out)


def pool(files):
    s = dict(tp=0, fp=0, fn=0, idsw=0, num_gt=0)
    for f in files:
        m = json.load(open(f))['metrics']['merged']
        for k in s: s[k] += m[k]
    return dict(mota=100 * (1 - (s['fp'] + s['fn'] + s['idsw']) / s['num_gt']), recall=100 * s['tp'] / s['num_gt'],
                precision=100 * s['tp'] / max(1, s['tp'] + s['fp']), gt=s['num_gt'])


if __name__ == '__main__':
    (OUT / 'all360').mkdir(parents=True, exist_ok=True)
    jobs = [(t, w) for ts in M.values() for t in ts for w in WS]
    with ProcessPoolExecutor(int(os.environ.get('J', 6))) as ex:
        for r in ex.map(all360, jobs):
            if r.startswith('FAIL'): print(r)
    res = {}
    for name, tags in M.items():
        res[name] = {}
        for view in ('e3', 'pdprev', 'all360'):
            reps = []
            for t in tags:
                fs = [OUT / 'all360' / f'{t}_{w}.json' if view == 'all360' else jpath(view, t, w) for w in WS]
                if all(Path(f).exists() for f in fs): reps.append(pool(fs))
            if reps:
                res[name][view] = {k: float(np.mean([r[k] for r in reps])) for k in reps[0]} | {'reps': len(reps)}
    json.dump(res, open(OUT / 'coda_pd_views.json', 'w'), indent=1)
    L = ['| Method | e3 MOTA / recall | pdprev MOTA / recall | all360 MOTA / recall |', '|---|---|---|---|']
    for n, r in res.items():
        L.append(f'| {n} | ' + ' | '.join(f"{r[v]['mota']:.1f} / {r[v]['recall']:.1f}" if v in r else '--' for v in ('e3', 'pdprev', 'all360')) + ' |')
    L.append('GT rows (SINS rep 1 basis): ' + ', '.join(f"{v} {res['SINS'][v]['gt']:.0f}" for v in ('e3', 'pdprev', 'all360') if v in res['SINS']))
    (OUT / 'coda_pd_views.md').write_text('\n'.join(L) + '\n')
    print('\n'.join(L))
