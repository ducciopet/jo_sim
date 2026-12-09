#!/usr/bin/env python3
"""LAPTOP variant (9/12): same procedure for ST, DFM, LVDOT, whose outputs exist only on the laptop (bags/*_out), GT/odom from bags/coda.
HOTA / DetA / AssA for the "n/a" baseline cells of the paper's CODa dev + exposed 11/12 table (laptop request 9/12).
Scoring only, existing outputs. Same procedure as the a9_rescore of 05/12: coda_eval.py with the args stored in each original e3
JSON (eval/results/coda_e3/<TAG>_<w>.json), output paths moved to the NAS copy, GT/odom from NAS coda_windows; pooled with
make_final_tables.pooled() (merged level, hota_alpha sums). A rescore is accepted only if fp/fn/idsw/num_gt equal the original.
Control: EMMC (outputs NAS baselines_out/eagermot_mc_out) must reproduce the table's EMMC HOTA (dev 62.0, exposed 61.0).
Availability on this PC / NAS (searched 9/12):
  EagerMOT 1 cam (EM): NAS baselines_out/eagermot_lab_laptop/eagermot_coda<w>.csv  -> rescored
  CenterPoint CODa + SimpleTrack (ST, bags/unimt_out/unimt_coda<w>_tracks.csv), DeepFusionMOT (DFM, bags/deepfusionmot_out/),
  LV-DOT exposed (LVDOT, bags/lvdot_out/lvdota_coda1x_*.bag): not on this PC nor the NAS (only seq 2/3/18 copies) -> not computable.
-> eval/results/final_v2/analysis/hota_baselines_9dec.{json,md}"""
import json, subprocess, sys
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
REPO = Path(__file__).resolve().parents[3]; sys.path.insert(0, str(REPO / 'eval/scripts/analysis')); sys.path.insert(0, str(REPO / 'eval'))
import make_final_tables as MT   # noqa: E402
NAS = Path('/mnt/nas-imperatore/datasets_SINS/derived'); E3 = REPO / 'eval/results/coda_e3'
OUT = REPO / 'eval/results/final_v2/analysis/hota_baselines_9dec_laptop'; PY = sys.executable
DEV = 'w1 w2 w3 10_w1 10_w2 10_w3 10_w4 10_w5 16_w1'.split(); EXP = '11_w1 11_w2 11_w3 12_w1 12_w2 12_w3'.split()
LOC = REPO / 'bags'
SRC = {'ST': LOC / 'unimt_out', 'DFM': LOC / 'deepfusionmot_out', 'LVDOT': LOC / 'lvdot_out'}
FLAGS = {'ignore_box', 'pd_everywhere', 'camera_only', 'ignore_undefined', 'pd_prev_observable'}


def win(w): return f'coda{w}' if '_' in w else f'coda0_{w}'


def one(job):
    tag, w = job; o = OUT / 'e3' / f'{tag}_{w}.json'; o.parent.mkdir(parents=True, exist_ok=True)
    orig = json.load(open(E3 / f'{tag}_{w}.json')); c = dict(orig['config'])
    c['run'] = str(SRC[tag] / Path(c['run']).name); c['gt'] = str(LOC / 'coda' / f'{win(w)}_gt.csv')
    c['odom'] = str(LOC / 'coda' / f'{win(w)}_odom'); c['out'] = str(o); c.setdefault('coda_root', '/mnt/nas-imperatore/datasets_SINS/CODa')
    for k in ('cam_json',):
        if c.get(k): c[k] = str(SRC[tag] / Path(c[k]).name)
    args = []
    for k, v in c.items():
        if v is None or v is False: continue
        if k in FLAGS:
            if v: args.append('--' + k.replace('_', '-'))
            continue
        args += ['--' + k.replace('_', '-'), str(v)]
    if not o.exists():
        r = subprocess.run([PY, str(REPO / 'eval/coda_eval.py'), *args], capture_output=True, text=True, cwd=REPO)
        if r.returncode: return tag, w, f'FAIL {r.stderr[-300:]}'
    a, b = orig['metrics']['merged'], json.load(open(o))['metrics']['merged']
    same = all(a[k] == b[k] for k in ('fp', 'fn', 'idsw', 'num_gt'))
    return tag, w, 'identical' if same else f"DIFF orig {[a[k] for k in ('fp','fn','idsw','num_gt')]} new {[b[k] for k in ('fp','fn','idsw','num_gt')]}"


if __name__ == '__main__':
    jobs = [(t, w) for t in SRC for w in DEV + EXP if (E3 / f'{t}_{w}.json').exists()]
    with ThreadPoolExecutor(4) as ex: chk = list(ex.map(one, jobs))
    for c in chk:
        if c[2] != 'identical': print(c)
    res = {}
    for split, W in (('dev', DEV), ('exposed 11/12', EXP)):
        for tag in SRC:
            mine = [c for c in chk if c[0] == tag and c[1] in W]
            if len(mine) != len(W): continue   # not all windows scored originally (LVDOT dev)
            ok = all(c[2] == 'identical' for c in mine)
            r = MT.pooled(OUT / 'e3', [tag], W)[0] if ok else None
            res[f'{split} {tag}'] = dict(check='fp/fn/idsw/num_gt identical in all windows' if ok else 'MISMATCH',
                                         **({k: round(r[k], 1) for k in ('mota', 'idf1', 'hota', 'deta', 'assa')} if r else {}))
            print(split, tag, res[f'{split} {tag}'])
    json.dump(dict(rule=__doc__, rescore_checks=[list(c) for c in chk], cells=res), open(OUT.with_suffix('.json'), 'w'), indent=1)
