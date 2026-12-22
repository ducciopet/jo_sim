#!/usr/bin/env python3
"""Thin class gate (sins v9-thinclass, track_thin_class_*), exact offline effect (22/12). The gate only changes what the tracker
publishes, nothing reads it back, so filtering the recorded outputs of a run gives the run the gate would have produced.
Removes the potentially_dynamic outputs whose class is a movable non-person one with L < 0.7, W < 0.3, h > 2 L, rescores.
usage (container, see rescore_local.sh): thin_class_offline.py <scores of the arm, .../e4/PS2> <out dir>"""
import json, os, sys, io, contextlib
from multiprocessing import Pool
from pathlib import Path
import numpy as np
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval')]
import coda_eval as C
from harness.ros_io import load_obstacles, load_track_classes
CL = {'car', 'bus', 'truck', 'motorbike', 'bicycle', 'horse'}; VIEWS = 'e3 e3/test e3ib state pdprev'.split()


def gated(run):
    p, f, t = load_obstacles(run); c = load_track_classes(run); L, W = p[['l', 'w']].max(axis=1), p[['l', 'w']].min(axis=1)
    x = (p.state == 'potentially_dynamic') & (L < .7) & (W < .3) & (p.h > 2 * L) & np.array([c.get((int(a), int(b))) in CL for a, b in zip(p.t_ns, p.track_id)], bool)
    q = p[~x]; gone = sorted(set(p.t_ns) - set(q.t_ns))      # keep the stamps of the emptied frames
    if gone: q = C.make_tracks(q.to_dict('records') + [dict(t_ns=int(t), track_id=C.EMPTY_FRAME_ID) for t in gone])
    return (q, f, t), int(x.sum()), sorted({(int(i), c[(int(a), int(i))]) for a, i in zip(p.t_ns[x], p.track_id[x])})


def one(job):
    name, src, out = job; jobs = [v for v in VIEWS if (Path(src) / v / name).exists()]; cfg = json.load(open(Path(src) / jobs[0] / name))['config']
    g, n, ids = gated(cfg['run']); C.load_obstacles = lambda *a: g
    for v in jobs:
        c = json.load(open(Path(src) / v / name))['config']; o = Path(out) / v / name; a = ['x', '--run', c['run'], '--gt', c['gt'], '--odom', c['odom'], '--out', str(o), '--ignore-order', c['ignore_order'], '--frames', c['frames'], '--state-buffer', str(c['state_buffer']), '--dyn-speed', str(c['dyn_speed'])]
        a += [f for f, k in (('--ignore-undefined', 'ignore_undefined'), ('--ignore-box', 'ignore_box'), ('--pd-prev-observable', 'pd_prev_observable')) if c[k]]; sys.argv = a
        with contextlib.redirect_stdout(io.StringIO()): C.main()
    return name, n, ids


if __name__ == '__main__':
    src, out = sys.argv[1:3]; names = sorted(p.name for p in (Path(src) / 'e3').glob('*.json')); r = {}
    with Pool(12) as pool:
        for name, n, ids in pool.imap_unordered(one, [(n, src, out) for n in names]): r[name] = dict(outputs_removed=n, tracks=ids)
    json.dump(r, open(Path(out) / 'removed.json', 'w'), indent=0); print(len(r), 'runs', sum(v['outputs_removed'] for v in r.values()), 'outputs removed')
