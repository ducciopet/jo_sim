#!/usr/bin/env python3
"""coda_v11vl in complete runs (23/12), all arms on the SAME run, e4: OFF = the tracks' own boxes; RI = completion of coda_v10vb on them (Python); VWT+UK = the new
steps recomputed in Python from the recorded points_thin cloud; ON = what the node published. usage (evaluation container): vehicle_box_live2.py <runs dir with <window>_r1> <tag>"""
import argparse, glob, json, os, re, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); D, TAG = sys.argv[1:3]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np, pandas as pd
import coda_eval as C, vehicle_box as VB
from vehicle_yaw import refit2
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import AnyReader, _connections, load_obstacles, load_odometry, load_track_classes, stamp_ns, typestore, yaw_from_quat
from harness.tracks import EMPTY_FRAME_ID, make_tracks
def read(b, topic):
    with AnyReader([Path(b)], default_typestore=typestore()) as r:
        for c, _, x in r.messages(_connections(r, topic=topic)): yield r.deserialize(x, c.msgtype)
def raw(b):
    R = []
    for m in read(b, '/sins/tracker/tracks'):
        t = stamp_ns(m.header); n = len(R)
        for d in m.detections:
            s = d.results[0].hypothesis.class_id
            if s in ('dynamic', 'potentially_dynamic'): R.append(dict(t_ns=t, track_id=int(d.id.split('_')[-1]), x=d.bbox.center.position.x, y=d.bbox.center.position.y, z=d.bbox.center.position.z, l=d.bbox.size.x, w=d.bbox.size.y, h=d.bbox.size.z, yaw=yaw_from_quat(d.bbox.center.orientation), state=s))
        if len(R) == n: R.append(dict(t_ns=t, track_id=EMPTY_FRAME_ID))
    return pd.DataFrame(R)
def one(d):
    w = os.path.basename(d)[:-3]; c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); run = f"{d}/{TAG}_v2_coda{w if '_' in w else '0_' + w}"; od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); m = json.load(open(d + '/manifest.json')); log = open(run + '_logs/det.log', errors='replace').read(); out = []
    out.append(f"{w} sins {m['sins_commit']} {m['profile']} latency {m['latency_ms']} drop {m['dropped_pct']} stereo timing lines {len(re.findall(r'.stereo_camera. camera timing', log))}\n   {re.findall(r'vehicle box: .*', log)[-1:]} clusters {re.findall(r'same tick: .*', log)[-1:]}")
    off = raw(run); on = load_obstacles(run)[0]; cl = load_track_classes(run); off['class'] = [cl.get((int(t), int(i)), '') for t, i in zip(off.t_ns, off.track_id)]; pts = {}; kb = []
    for q in read(run, '/sins/dbscan_detector/fused/points_thin'): pts[str(stamp_ns(q.header))] = np.frombuffer(bytes(q.data), np.float32).reshape(-1, q.point_step // 4)[:, :3]; kb.append(len(q.data) / 1e3)
    # velocity and age are only in the published message, whose id can differ from the track's: match on z and height, which the completion never changes
    V = {}; [V.setdefault((int(r.t_ns), r.z, r.h), []).append((r.vx, r.vy, r.score)) for r in on[on.l.notna()].itertuples()]; X = np.array([V.get((int(t), a, b), [(0., 0., 0.)])[0] for t, a, b in zip(off.t_ns, off.z, off.h)]); off['vx'], off['vy'], off['score'] = X.T
    out.append(f"   velocity found for {np.mean([(int(t), a, b) in V for t, a, b in zip(off.t_ns, off.z, off.h) if a == a]):.3f} of the raw rows (the joined ones have none)")
    out.append(f"   points_thin recorded {len(pts)} of {off.t_ns.nunique()} scans, KB median {np.median(kb):.0f} max {max(kb):.0f}"); r2, n, _ = refit2(off, pts, od, True)
    for a, p in (('OFF', off), ('RI', VB.complete(off, od, 'RI')[0]), ('VWT+UK', VB.complete(r2, od, 'RI', 'UK')[0]), ('ON', on)):
        q, g, _ = C.joint_ignore(make_tracks(p.assign(**{'class': ''}).to_dict('records')) if a != 'ON' else p, ign, fr, od, z, c); M = evaluate(gt, q, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g)).to_dict(); out.append(f"   {a:7s} MOTA {100 * M['mota']:.1f} FP {M['fp']} FN {M['fn']} IDSW {M['idsw']}  error {M['fp'] + M['fn'] + M['idsw']}")
    return '\n'.join(out)
if __name__ == '__main__':
    from multiprocessing import Pool
    with Pool(3) as P: print('\n'.join(P.map(one, sorted(glob.glob(f'{D}/*_r1')))))
