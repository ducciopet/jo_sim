#!/usr/bin/env python3
"""LV-DOT published cycle on ForeLab (22/12), same quantity as q3_summary_17dec.md (lab): time between consecutive
/onboard_detector/dynamic_bboxes messages (record time, bag played at 1x on the LOQ), over the 6 calibrated runs of 19/12.
The gate on foreign load was not logged for these runs (night chain, one job at a time). -> eval/results/forelab/lvdot_cycle.json"""
import json
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
J = Path(__file__).resolve().parents[3]; T = '/onboard_detector/dynamic_bboxes'; out = {}
for s in ('moving', 'steady'):
    for f in ('F', 'F2', 'F3'):
        b = J / f'bags/forelab_loq/ros1_out/lvdot{f}_forelab_{s}.bag'
        with AnyReader([b]) as r: t = np.array([t for _, t, _ in r.messages([c for c in r.connections if c.topic == T])])
        d = np.diff(t) / 1e6
        out[f'{f}_{s}'] = dict(n=len(d), median=round(float(np.median(d)), 1), p90=round(float(np.percentile(d, 90)), 1), max=round(float(d.max()), 1), over100=round(float((d > 100).mean()), 5))
        print(f, s, out[f'{f}_{s}'])
json.dump(out, open(J / 'eval/results/forelab/lvdot_cycle.json', 'w'), indent=1)
