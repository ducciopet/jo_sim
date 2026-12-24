#!/usr/bin/env python3
"""Offline estimate on e4 (24/12) of "a still two-wheeler is not taller than 1.5 m" (a bicycle, motorcycle or scooter without a rider; one bound, no sweep), output only.
usage (evaluation container): bike_max_height.py <PS2 json dir> <out csv> <arm dir> [<arm dir>...]"""
import argparse, glob, json, os, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3]; os.chdir(J); E, OUT, *D = sys.argv[1:]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval')]
import numpy as np, pandas as pd
import coda_eval as C
from multiprocessing import Pool
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_obstacles, load_odometry, load_track_classes
from harness.tracks import EMPTY_FRAME_ID, make_tracks
def one(q):
    a, w, k = q; c = argparse.Namespace(**json.load(open(f'{E}/PS2_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); d = f'{a}/{w}_r{k}'; s = d + '/selected.json'; d += '_rerun' if os.path.exists(s) and json.load(open(s))['use'] == 'rerun' else ''; n = os.path.basename(a.rstrip('/'))
    run = f"{d}/{n if k == 1 else f'{n}r{k}'}_v2_coda{w if '_' in w else '0_' + w}"; p = load_obstacles(run)[0]; cl = load_track_classes(run); o = C.objects(p).copy(); b = np.array([cl.get((int(t), int(i)), '') in ('bicycle', 'motorcycle', 'motorbike') for t, i in zip(o.t_ns, o.track_id)], bool) & (o.state == 'potentially_dynamic').to_numpy(); hit = b & (o.h > 1.5).to_numpy()
    x = o[~hit]; on = make_tracks(x.to_dict('records') + [dict(t_ns=int(t), track_id=EMPTY_FRAME_ID) for t in np.setdiff1d(p.t_ns.unique(), x.t_ns.unique())]); r = dict(arm=n, w=w, k=k, still_bikes=int(b.sum()), hits=int(hit.sum()))
    for m, y in (('off', p), ('on', on)):
        y, g, _ = C.joint_ignore(y, ign, fr, od, z, c); M = evaluate(gt, y, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g)).to_dict(); r.update({f'{m}_{e}': M[e] for e in ('fp', 'fn', 'idsw')}, num_gt=M['num_gt'])
    return r
if __name__ == '__main__':
    q = [(a, os.path.basename(x).rsplit('_r', 1)[0], int(x[-1])) for a in D for x in sorted(glob.glob(a + '/*_r[0-9]'))]
    with Pool(9) as P: A = pd.DataFrame(P.map(one, q, chunksize=1))
    A.to_csv(OUT, index=False); [A.__setitem__(m, A[f'{m}_fp'] + A[f'{m}_fn'] + A[f'{m}_idsw']) for m in ('off', 'on')]; A['x'] = A.on - A.off
    for a, g in A.groupby('arm'):
        s = g.sum(numeric_only=True); print(f"{a}: runs {len(g)} MOTA {100 * (1 - s.off / s.num_gt):.2f} -> {100 * (1 - s.on / s.num_gt):.2f}  FP {s.off_fp:.0f} -> {s.on_fp:.0f} FN {s.off_fn:.0f} -> {s.on_fn:.0f} IDSW {s.off_idsw:.0f} -> {s.on_idsw:.0f}  better {(g.x < 0).sum()} worse {(g.x > 0).sum()} equal {(g.x == 0).sum()}  still two-wheeler rows {s.still_bikes:.0f}, dropped {s.hits:.0f}")
