#!/usr/bin/env python3
"""Scores of track_coast_needs_motion (30/12; rule in chain_coastmotion36_aw.sh): e4 errors, moving agents alone, jumps of still tracks, for the arms of a tracker replay or of complete runs; scans equal between arms.
Dev windows 0 and 10 with in_fov made again with the corrected front camera. usage (evaluation container): coast_score.py <pattern of the run, {w} and {a}> <pattern of the topic prefix, {a}, or -> <base arm,arm,...> [json out]"""
import argparse, json, os, sys; from pathlib import Path; J = Path(__file__).resolve().parents[3]; os.chdir(J); RUN, TOP, ARMS = sys.argv[1:4]; ARMS = ARMS.split(','); OUT = sys.argv[4] if len(sys.argv) > 4 else None; sys.argv = ['x']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd, coda_eval as C, rosbag2_py as rb; from multiprocessing import Pool; from harness.metrics import EvalConfig, evaluate; from harness.ros_io import load_obstacles, load_odometry; from rclpy.serialization import deserialize_message as de; from vision_msgs.msg import Detection3DArray
D = str(J.parents[1] / 'datasets_SINS/derived'); SETS = {'dev': '0_s1 0_s2 0_s3 10_s1 10_s2 10_s3 10_s4 10_s5 16_s1'.split(), 'unseen': '2_s1 2_s2 2_s3 2_s4 3_s1 3_s2 18_s1 18_s2 18_s3'.split()}
def jumps(run, topic):     # as still_jumps.py
    T = {}; R = rb.SequentialReader(); R.open(rb.StorageOptions(uri=run, storage_id='mcap'), rb.ConverterOptions('', '')); R.set_filter(rb.StorageFilter(topics=[topic]))
    while R.has_next():
        m = de(R.read_next()[1], Detection3DArray); t = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        for d in m.detections: T.setdefault(d.id, []).append((t, d.bbox.center.position.x, d.bbox.center.position.y, max(d.bbox.size.x, d.bbox.size.y), d.results[0].hypothesis.class_id if d.results else ''))
    return sum((b[0] - a[0]) > 1e9 and np.hypot(a[1] - b[1], a[2] - b[2]) > max(2, a[3], b[3]) and a[4] != 'dynamic' for L in T.values() for a, b in zip(L, L[1:]))
def one(w):
    c = argparse.Namespace(**json.load(open(f"eval/results/dev/smallbox36_aw/e4_SB_{w.replace('_s', '_w')}.json"))['config']); c.gt = f'{D}/frontcal_root/derived/coda_windows_fov/coda{w}_gt.csv' if w[:2] in ('0_', '10') else c.gt; od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); R, K = {}, {}
    for a in ARMS:
        run = RUN.format(w=w, a=a); pre = None if TOP == '-' else TOP.format(a=a); o = load_obstacles(run, topic=pre and pre + '/obstacles')[0]; p, gate, _ = C.joint_ignore(o, ign, fr, od, z, c); R[a] = {}
        for m in ('full', 'dynamic_only'): s = evaluate(gt, p, EvalConfig(match_dist=c.match_dist, label_mode=m, skip_missing_gt=False, frame_times=None, pred_gate_fn=gate)).to_dict(); R[a][m] = [s['fp'], s['fn'], s['idsw'], s['num_gt']]
        R[a]['jumps'] = int(jumps(run, pre + '/tracks' if pre else '/sins/tracker/tracks')); K[a] = {t: sorted(map(tuple, g[['x', 'y', 'z', 'l', 'w', 'h', 'state']].round(4).astype(str).to_numpy())) for t, g in o.groupby('t_ns')}
    b = K[ARMS[0]]; R['same'] = {a: [sum(b[t] == K[a][t] for t in set(b) & set(K[a])), len(set(b) & set(K[a]))] for a in ARMS[1:]}; return w, R
if __name__ == '__main__':
    with Pool(9) as P: R = dict(P.map(one, sum(SETS.values(), []), chunksize=1))
    if OUT: json.dump(R, open(OUT, 'w'), indent=1)
    for a in ARMS[1:]: print(f'scans equal to {ARMS[0]}: {a}', '%d of %d' % tuple(np.sum([R[w]['same'][a] for w in R], 0)))
    for S, W in SETS.items():
        for m in ('full', 'dynamic_only'):
            for a in ARMS:
                q = np.sum([R[w][a][m] for w in W], 0); e = {w: sum(R[w][a][m][:3]) - sum(R[w][ARMS[0]][m][:3]) for w in W}; print(f'{S:6s} {m:12s} {a:5s} errors {q[:3].sum()} MOTA {100 * (1 - q[:3].sum() / q[3]):.2f} fp fn idsw {q[:3].tolist()} | change by window', {w: int(x) for w, x in e.items() if x})
        print(f'{S:6s} jumps of still tracks', {a: sum(R[w][a]['jumps'] for w in W) for a in ARMS})
