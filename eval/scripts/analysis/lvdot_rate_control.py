#!/usr/bin/env python3
"""LV-DOT on CODa 11/12: does the change come from the calibration or from the PC? Three groups of 3 reps, same scoring (e4), corrected ground truth:
lab PC with the file of CODa (coda_v3, 10-23 Hz), LOQ with the file of CODa (30 Hz), LOQ with the corrected camera (30 Hz).
LV-DOT assumes a fixed step of 0.033 s (30 Hz timers). usage: lvdot_rate_control.py <rescore dir>"""
import json, os, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent)); import rescore_e4 as E   # noqa: E402
from rosbags.highlevel import AnyReader   # noqa: E402
T = Path(sys.argv[1]).resolve(); W = '11_w1 11_w2 11_w3 12_w1 12_w2 12_w3'.split(); B = E.D / 'baselines_frontcal_30dec'
GR = {'lab, old cal.': E.D / 'baselines_ext/lvdot/coda_v3', 'LOQ, old cal.': B / 'lvdot_control_oldcal', 'LOQ, new cal.': B / 'lvdot'}; jobs = []
for v in ('all360', 'e3', 'state'):
    for g, d in GR.items():
        for w in W:
            for k in (1, 2, 3):
                c = json.load(open(T / f"joint/lvdot_v3/{v}/LVDOTV3F{'' if k == 1 else k}_coda{w}.json"))['config']; o = T / f"lvdot_control/{v}/{g.replace(', ', '_').replace(' ', '').strip('.')}/{w}_r{k}.json"; jobs.append((dict(c, run=str(d / f'lvdotF{k}_coda{w}.bag')), o))
def one(j):
    c, o = j; x = c.pop('exclude_frames_of', None); o.parent.mkdir(parents=True, exist_ok=True)
    if not o.exists():
        q = subprocess.run(E.command(c, 'joint', o) + (['--exclude-frames-of', x] if x else []), capture_output=True, text=True, env=dict(os.environ, OMP_NUM_THREADS='1', CODA_EVAL_CACHE=str(E.J / 'bags/rescore_cache')))
        assert q.returncode == 0, q.stderr[-400:]
with ThreadPoolExecutor(10) as ex: list(ex.map(one, jobs))
def hz(f):
    with AnyReader([f]) as r: return next(c.msgcount for c in r.connections if c.topic.endswith('tracked_bboxes')) / (r.duration / 1e9)
for g, d in GR.items():
    a = g.replace(', ', '_').replace(' ', '').strip('.'); print(f'{g}: rate {[round(np.mean([hz(d / f"lvdotF{k}_coda{w}.bag") for k in (1, 2, 3)]), 1) for w in W]} Hz')
    for v in ('all360', 'e3'):
        M = [[json.load(open(T / f'lvdot_control/{v}/{a}/{w}_r{k}.json'))['metrics']['merged'] for w in W] for k in (1, 2, 3)]; s = lambda q, k: sum(x[k] for x in q)
        print(f'  {v:7s} MOTA per rep', [round(100 * (1 - (s(q, 'fp') + s(q, 'fn') + s(q, 'idsw')) / s(q, 'num_gt')), 1) for q in M], 'recall', round(np.mean([100 * s(q, 'tp') / s(q, 'num_gt') for q in M]), 1), 'fp', round(np.mean([s(q, 'fp') for q in M])), 'fn', round(np.mean([s(q, 'fn') for q in M])), 'idsw', round(np.mean([s(q, 'idsw') for q in M])))
