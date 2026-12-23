#!/usr/bin/env python3
"""Offline estimate (23/12): a still object keeps a vehicle class only once it has been seen at least 1 m long (longest side of the published box so far, per id); otherwise its
potentially_dynamic rows are dropped, as the tracker would do by not accepting the class. e4 on recorded runs.
usage (evaluation container): vehicle_min_length.py <PS2 json dir> <out csv> <arm dir> [<arm dir>...]    (arm dir holds <window>_r<k>)"""
import argparse, glob, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, OUT, *D = sys.argv[1:]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_obstacles, load_odometry, load_track_classes
from harness.tracks import EMPTY_FRAME_ID, make_tracks
def one(d):
    a = os.path.basename(os.path.dirname(d)); w, k = os.path.basename(d).rsplit('_r', 1); s = d + '/selected.json'
    if os.path.exists(s) and json.load(open(s))['use'] == 'rerun': d += '_rerun'
    run = f"{d}/{a if k == '1' else a + 'r' + k}_v2_coda{w if '_' in w else '0_' + w}"; c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); p = load_obstacles(run)[0]; cl = load_track_classes(run); o = C.objects(p).sort_values('t_ns').copy()
    o['c'] = [cl.get((int(t), int(i)), '') for t, i in zip(o.t_ns, o.track_id)]; o['L'] = o[['l', 'w']].max(axis=1).groupby(o.track_id).cummax(); drop = o.c.isin(['car', 'truck', 'bus']) & (o.L < 1.0) & (o.state == 'potentially_dynamic'); q = o[~drop].drop(columns=['c', 'L']); q = make_tracks(q.to_dict('records') + [dict(t_ns=int(t), track_id=EMPTY_FRAME_ID) for t in np.setdiff1d(p.t_ns.unique(), q.t_ns.unique())]); R = dict(arm=a, w=w, k=int(k), dropped=int(drop.sum()))
    for n, x in (('off', p), ('on', q)):
        y, g, _ = C.joint_ignore(x, ign, fr, od, z, c); M = evaluate(gt, y, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g)).to_dict(); R.update({f'{n}_{m}': M[m] for m in ('fp', 'fn', 'idsw')}, num_gt=M['num_gt'])
    return R
if __name__ == '__main__':
    with Pool(12) as P: A = pd.DataFrame(P.map(one, sorted(x for d in D for x in glob.glob(d + '/*_r[0-9]')), chunksize=1))
    A.to_csv(OUT, index=False); [A.__setitem__(n, A[f'{n}_fp'] + A[f'{n}_fn'] + A[f'{n}_idsw']) for n in ('off', 'on')]; A['x'] = A.on - A.off
    for a, g in A.groupby('arm'):
        s = g.sum(numeric_only=True); print(f"\n{a}: runs {len(g)} MOTA {100 * (1 - s.off / s.num_gt):.2f} -> {100 * (1 - s.on / s.num_gt):.2f}  FP {s.off_fp:.0f} -> {s.on_fp:.0f} FN {s.off_fn:.0f} -> {s.on_fn:.0f} IDSW {s.off_idsw:.0f} -> {s.on_idsw:.0f}  better {(g.x < 0).sum()} worse {(g.x > 0).sum()} equal {(g.x == 0).sum()}  rows dropped {s.dropped:.0f}")
        if 'new' not in E: print(g.pivot_table(index='w', columns='k', values='x').to_string())
