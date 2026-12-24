#!/usr/bin/env python3
"""track_occupied_share in complete runs (24/12), same run, e4: ON = what the node published; NO = the same with the labels the rule took away put back (the tracks that
/sins/tracker/tracks calls dynamic and the output does not; vehicles left alone). usage (evaluation container): occupied_live_e4.py <runs dir with <window>_r1> <tag>"""
import argparse, glob, json, os, re, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); D, TAG = sys.argv[1:3]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np
import coda_eval as C
from multiprocessing import Pool
from occupied_live import tracks
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_obstacles, load_odometry
from harness.tracks import EMPTY_FRAME_ID, make_tracks
def one(d):
    w = os.path.basename(d)[:-3]; c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); run = f"{d}/{TAG}_v2_coda{w if '_' in w else '0_' + w}"; od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); m = json.load(open(d + '/manifest.json')); log = open(run + '_logs/det.log', errors='replace').read()
    on = load_obstacles(run)[0]; tr = tracks(run, '/sins/tracker/tracks'); R = on[on.l.notna()].to_dict('records'); at = {(int(r['t_ns']), int(r['track_id'])): r for r in R}; back = relab = 0
    for t, v in tr.items():
        for i, x, y, zz, l, ww, h, yaw, vx, vy, cl in v:
            if cl in ('car', 'truck', 'bus'): continue
            r = at.get((t, i))
            if r is None: R.append(dict(R[0], t_ns=t, track_id=i, x=x, y=y, z=zz, l=l, w=ww, h=h, yaw=yaw, vx=vx, vy=vy, state='dynamic')); back += 1
            elif r['state'] != 'dynamic': r['state'] = 'dynamic'; relab += 1
    ts = {int(r['t_ns']) for r in R}; no = make_tracks(R + [dict(t_ns=int(t), track_id=EMPTY_FRAME_ID) for t in on.t_ns.unique() if int(t) not in ts]); out = [f"{w} sins {m['sins_commit']} {m['profile']} latency {m['latency_ms']} drop {m['dropped_pct']}; not published {back}, made still {relab}"] + ['   ' + x for x in re.findall(r'(?:occupied before|vehicle box|vehicle min length): .*', log)[-3:]]
    for a, p in (('NO', no), ('ON', on)):
        q, g, _ = C.joint_ignore(p, ign, fr, od, z, c); M = evaluate(gt, q, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g)).to_dict(); out.append(f"   {a:3s} MOTA {100 * M['mota']:.1f} FP {M['fp']} FN {M['fn']} IDSW {M['idsw']}  errors {M['fp'] + M['fn'] + M['idsw']}")
    return '\n'.join(out)
if __name__ == '__main__':
    with Pool(3) as P: print('\n'.join(P.map(one, sorted(glob.glob(f'{D}/*_r1')))))
