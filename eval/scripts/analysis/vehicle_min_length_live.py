#!/usr/bin/env python3
"""track_vehicle_min_length in complete runs (23/12), same run: NO = published boxes without the rule, recomputed in Python from the raw tracks and points_thin
(coda_v11vl steps), RULE = the rule on them, ON = what the node published. usage (evaluation container): vehicle_min_length_live.py <runs dir with <window>_r1> <tag>"""
import argparse, glob, json, os, re, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); D, TAG = sys.argv[1:3]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np
import coda_eval as C, vehicle_box as VB
from vehicle_yaw import refit2
from vehicle_box_live2 import raw, read
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_obstacles, load_odometry, load_track_classes, stamp_ns
from harness.tracks import EMPTY_FRAME_ID, make_tracks
VEH = ['car', 'truck', 'bus']
def one(d):
    w = os.path.basename(d)[:-3]; c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); run = f"{d}/{TAG}_v2_coda{w if '_' in w else '0_' + w}"; od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); m = json.load(open(d + '/manifest.json')); log = open(run + '_logs/det.log', errors='replace').read()
    off = raw(run); on = load_obstacles(run)[0]; cl = load_track_classes(run); off['class'] = [cl.get((int(t), int(i)), '') for t, i in zip(off.t_ns, off.track_id)]; pts = {str(stamp_ns(q.header)): np.frombuffer(bytes(q.data), np.float32).reshape(-1, q.point_step // 4)[:, :3] for q in read(run, '/sins/dbscan_detector/fused/points_thin')}
    V = {}; [V.setdefault((int(r.t_ns), r.z, r.h), []).append((r.vx, r.vy, r.score)) for r in on[on.l.notna()].itertuples()]; X = np.array([V.get((int(t), a, b), [(0., 0., 0.)])[0] for t, a, b in zip(off.t_ns, off.z, off.h)]); off['vx'], off['vy'], off['score'] = X.T
    r2, _, _ = refit2(off, pts, od, True); no = VB.complete(r2, od, 'RI', 'UK')[0]; k = no[no.l.notna()].sort_values('t_ns', kind='stable').copy(); k['L'] = k[['l', 'w']].max(axis=1).groupby(k.track_id).cummax(); s = k['class'].isin(VEH) & (k.state == 'potentially_dynamic') & (k.L < 1.0)
    rule = k[~s].drop(columns='L'); on_ = on[on.l.notna()]; key = lambda q: {(int(r.t_ns), round(r.x, 1), round(r.y, 1), round(r.z, 2), r.state) for r in q.itertuples()}; A, B = key(rule), key(on_); gone = {(int(r.t_ns), round(r.z, 3), round(r.h, 3)) for r in k[s].itertuples()}; still = sum((int(r.t_ns), round(r.z, 3), round(r.h, 3)) in gone for r in on_.itertuples())
    out = [f"{w} sins {m['sins_commit']} {m['profile']} latency {m['latency_ms']} drop {m['dropped_pct']}", f"   {re.findall(r'vehicle min length: .*', log)[-1:]} {re.findall(r'[0-9]+ scans without points', log)[-1:]}", f"   rows: rule {len(rule)} node {len(on_)} equal within 10 cm {len(A & B)}; dropped by the rule {int(s.sum())}, of these still published by the node {still}"]
    for a, p in (('NO', no), ('RULE', rule), ('ON', on)):
        if a != 'ON': p = make_tracks(p.assign(**{'class': ''}).to_dict('records') + [dict(t_ns=int(t), track_id=EMPTY_FRAME_ID) for t in np.setdiff1d(on.t_ns.unique(), p.t_ns.unique())])
        q, g, _ = C.joint_ignore(p, ign, fr, od, z, c); M = evaluate(gt, q, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g)).to_dict(); out.append(f"   {a:5s} MOTA {100 * M['mota']:.1f} FP {M['fp']} FN {M['fn']} IDSW {M['idsw']}  errors {M['fp'] + M['fn'] + M['idsw']}")
    return '\n'.join(out)
if __name__ == '__main__':
    from multiprocessing import Pool
    with Pool(3) as P: print('\n'.join(P.map(one, sorted(glob.glob(f'{D}/*_r1')))))
