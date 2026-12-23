#!/usr/bin/env python3
"""track_vehicle_box in complete runs (23/12): the output of each run (ON) against the tracks' own boxes of the SAME run (OFF, from /sins/tracker/tracks),
e4. usage (evaluation container): vehicle_box_live.py <runs dir with <window>_r1> <tag>"""
import argparse, glob, json, os, re, sys
from pathlib import Path
import numpy as np, pandas as pd
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval')]
import coda_eval as C
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import AnyReader, _connections, load_obstacles, load_odometry, stamp_ns, typestore, yaw_from_quat
from harness.tracks import EMPTY_FRAME_ID, make_tracks
def raw(b):
    R = []
    with AnyReader([Path(b)], default_typestore=typestore()) as r:
        for c, _, x in r.messages(_connections(r, topic='/sins/tracker/tracks')):
            m = r.deserialize(x, c.msgtype); t = stamp_ns(m.header); n = len(R)
            for d in m.detections:
                s = d.results[0].hypothesis.class_id
                if s in ('dynamic', 'potentially_dynamic'): p, q = d.bbox.center.position, d.bbox.size; R.append(dict(t_ns=t, track_id=int(d.id.split('_')[-1]), x=p.x, y=p.y, z=p.z, l=q.x, w=q.y, h=q.z, yaw=yaw_from_quat(d.bbox.center.orientation), state=s))
            if len(R) == n: R.append(dict(t_ns=t, track_id=EMPTY_FRAME_ID))
    return make_tracks(R)
D, TAG = sys.argv[1:3]
for d in sorted(glob.glob(f'{D}/*_r1')):
    w = os.path.basename(d)[:-3]; c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); run = f"{d}/{TAG}_v2_coda{w if '_' in w else '0_' + w}"; od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); m = json.load(open(d + '/manifest.json')); log = open(run + '_logs/det.log', errors='replace').read()
    print(w, 'sins', m['sins_commit'], m['profile'], 'latency', m['latency_ms'], 'drop', m['dropped_pct'], 'stereo timing lines', len(re.findall(r'\[stereo_camera\] camera timing', log)), re.findall(r'vehicle box: .*', log)[-1:])
    for n, p in (('OFF', raw(run)), ('ON ', load_obstacles(run)[0])):
        q, g, _ = C.joint_ignore(p, ign, fr, od, z, c); M = evaluate(gt, q, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g)).to_dict(); print('  ', n, f"MOTA {100 * M['mota']:.1f} FP {M['fp']} FN {M['fn']} IDSW {M['idsw']}  error {M['fp'] + M['fn'] + M['idsw']}  rows {int(p.l.notna().sum())}")
