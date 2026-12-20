#!/usr/bin/env python3
"""UniMT /unimt/tracks (MarkerArray, box_marker() of infer_jo*.py: LINE_LIST over EDGES, odom frame, id = track id,
ns 'unimt_<label>') -> CSV tracks for coda_eval.py --method simpletrack (t_ns, id, label, x, y, z, l, w, h, yaw, score;
id -1 = empty frame). Box decoding as eval/baselines/eagermot/export_inputs*.py (corners p[0], p[1], p[3], z centre).
No score in the markers: 1.0. usage: tracks_to_csv.py <run.bag> <out.csv>"""
import sys
import numpy as np, pandas as pd
from pathlib import Path
from rosbags.highlevel import AnyReader
rows, n_msg = [], 0
with AnyReader([Path(sys.argv[1])]) as r:
    cons = [c for c in r.connections if c.topic == '/unimt/tracks']
    assert cons, 'no /unimt/tracks in ' + sys.argv[1]
    for c, t, raw in r.messages(cons):
        m = r.deserialize(raw, c.msgtype); n_msg += 1
        boxes = [k for k in m.markers if k.action == 0 and len(k.points) == 24]
        if not boxes:
            rows.append(dict(t_ns=int(t), id=-1, label='', x=0, y=0, z=0, l=0, w=0, h=0, yaw=0, score=0)); continue
        for k in boxes:
            ts = k.header.stamp.sec * 10**9 + k.header.stamp.nanosec
            p = np.array([[q.x, q.y, q.z] for q in k.points]); c0, c1, c2 = p[0], p[1], p[3]
            z0, z1 = p[:, 2].min(), p[:, 2].max(); ctr = p[[0, 1, 3, 5]].mean(0)
            rows.append(dict(t_ns=int(ts), id=int(k.id), label=k.ns.replace('unimt_', ''), x=ctr[0], y=ctr[1], z=(z0 + z1) / 2,
                             l=np.linalg.norm(c0 - c1), w=np.linalg.norm(c1 - c2), h=z1 - z0,
                             yaw=np.arctan2(c0[1] - c1[1], c0[0] - c1[0]), score=1.0))
df = pd.DataFrame(rows); df.to_csv(sys.argv[2], index=False, float_format='%.4f')
print(f'{sys.argv[2]}: {n_msg} msgs, {int((df.id >= 0).sum())} track rows, {df[df.id >= 0].id.nunique()} ids, labels {df[df.id >= 0].label.value_counts().to_dict()}')
