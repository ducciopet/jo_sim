#!/usr/bin/env python3
"""tab:datasets ForeLab row, same definitions as the lab branch of eval/scripts/recovered_dell/datasets_table_dell.py:
annotated frames = distinct GT stamps, duration = last - first stamp, agents = distinct GT track ids summed over the
sequences, agent-frames = GT rows. Source: the lever-arm GT bags/forelab_loq/prepared_lever/forelab_<seq>_gt.csv (all
classes are persons). Scans = prepare.json scans_in_overlap. -> eval/results/forelab/datasets_row.json"""
import json, numpy as np, pandas as pd
from pathlib import Path
R = Path(__file__).resolve().parents[3]; P = R / 'bags/forelab_loq/prepared_lever'
out = dict(sequences=0, scans=0, annotated_frames=0, duration_s=0.0, person_agents=0, person_agent_frames=0, per_seq={})
for s in ('moving', 'steady'):
    g = pd.read_csv(P / f'forelab_{s}_gt.csv'); j = json.load(open(P / f'forelab_{s}_prepare.json'))
    t = np.sort(g.t_ns.unique()); d = dict(scans=j['scans_in_overlap'], annotated_frames=len(t), duration_s=round((t[-1] - t[0]) / 1e9, 1),
                                           person_agents=int(g.track_id.nunique()), person_agent_frames=len(g), in_fov_share=round(float(g.in_fov.mean()), 4))
    out['per_seq'][s] = d; out['sequences'] += 1
    for k in ('scans', 'annotated_frames', 'duration_s', 'person_agents', 'person_agent_frames'): out[k] += d[k]
out['duration_min'] = round(out['duration_s'] / 60, 1)
(R / 'eval/results/forelab').mkdir(parents=True, exist_ok=True)
json.dump(out, open(R / 'eval/results/forelab/datasets_row.json', 'w'), indent=1); print(json.dumps(out, indent=1))
