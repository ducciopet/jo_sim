#!/usr/bin/env python3
"""track_bike_max_height (24/12): does the node do what the rule says? Same process: every still two-wheeler of its tracks taller than 1.5 m must be absent from the obstacles, every
other one present. With <window> also e4 on the same run: ON = published, NO = with the dropped boxes put back.
usage (evaluation container): bike_live.py <bag> [<tracks topic> <obstacles topic>] | bike_live.py <bag> <window>"""
import argparse, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); A = sys.argv[1:]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np
from collections import Counter
from occupied_live import boxes, read
from harness.ros_io import stamp_ns, yaw_from_quat
b = A[0]; tt, ot = A[1:3] if len(A) == 3 else ('/sins/tracker/tracks', '/perception/tracked_dynamic_obstacles'); ob = boxes(b, ot); n = Counter(); gone = []
for m in read(b, tt):
    t = stamp_ns(m.header)
    if t not in ob: continue
    n['scans'] += 1; a = {r[0]: r for r in ob[t]}
    for d in m.detections:
        if len(d.results) < 2 or d.results[1].hypothesis.class_id not in ('bicycle', 'motorcycle', 'motorbike') or d.results[0].hypothesis.class_id != 'potentially_dynamic': continue
        i = int(d.id.split('_')[-1]); p, s = d.bbox.center.position, d.bbox.size; tall = s.z > 1.5; n[f"{'tall' if tall else 'low'} / {'published' if i in a else 'absent'}"] += 1
        if tall and i not in a: gone.append(dict(t_ns=t, track_id=i, x=p.x, y=p.y, z=p.z, l=s.x, w=s.y, h=s.z, yaw=yaw_from_quat(d.bbox.center.orientation), vx=0., vy=0., state='potentially_dynamic'))
print(b.split('/')[-2] if len(A) == 3 else os.path.basename(b), ot, dict(n), 'tracks dropped', sorted({g['track_id'] for g in gone}))
if len(A) == 2:
    import coda_eval as C
    from harness.metrics import EvalConfig, evaluate
    from harness.ros_io import load_obstacles, load_odometry
    from harness.tracks import EMPTY_FRAME_ID, make_tracks
    c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{A[1]}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); on = load_obstacles(b)[0]; r = on[on.l.notna()].to_dict('records'); r += [dict(r[0], **g) for g in gone]; ts = {int(x['t_ns']) for x in r}; no = make_tracks(r + [dict(t_ns=int(t), track_id=EMPTY_FRAME_ID) for t in on.t_ns.unique() if int(t) not in ts])
    for k, p in (('NO', no), ('ON', on)):
        q, g, _ = C.joint_ignore(p, ign, fr, od, z, c); M = evaluate(gt, q, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g)).to_dict(); print(f"   {k} MOTA {100 * M['mota']:.1f} FP {M['fp']} FN {M['fn']} IDSW {M['idsw']} errors {M['fp'] + M['fn'] + M['idsw']}")
