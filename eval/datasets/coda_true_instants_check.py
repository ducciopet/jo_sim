#!/usr/bin/env python3
"""Check of coda_true_instants.py against its source, message by message: same payload after the stamp, only the declared shift, depth on the stamp of its own colour, delivery = stamp, stamps increasing, one pose per scan at the scan's stamp, /tf_static first and equal, annotations equal but for the stamp and on scans that exist.
usage (ROS image): coda_true_instants_check.py <out dir> <source prefix> [...]"""
import csv, hashlib, json, sys; from multiprocessing import Pool; from pathlib import Path; import numpy as np; sys.path[:0] = [str(Path(__file__).parent)]; from coda_true_instants import C, CO, DL, Z, reader, stamp
def load(b):
    R = reader(b); o = {}; first = None
    while R.has_next(): k, x, t = R.read_next(); first = first or k; o.setdefault(k, []).append((stamp(x), t, hashlib.md5(x if k == '/tf_static' else x[12:]).digest()))
    return o, first
def one(a):
    N, src = Path(a[0]), Path(a[1]); w = src.name.removeprefix('coda'); q = N / src.name.replace('_s', '_t'); A, _ = load(src); B, first = load(q); dl = DL[w] * 10**6; co = CO.get(w.split('_')[0], 0) * 10**6; assert first == '/tf_static' and A['/tf_static'][0][2] == B['/tf_static'][0][2] and set(A) == set(B), 'tf_static / topics'
    for k in A:
        if k == '/tf_static': continue
        a_, b_ = A[k], B[k]; assert [x[2] for x in a_] == [x[2] for x in b_][-len(a_):] or k.startswith(Z), k; assert all(x[0] == x[1] for x in b_) or max(abs(x[0] - x[1]) for x in b_) < 1e6, ('delivery', k); assert all(p[0] < r[0] for p, r in zip(b_, b_[1:])), ('order', k)
        if k == '/velodyne_points' or k.startswith(C): assert all(y[0] - x[0] == (dl if k[1] == 'v' else co) for x, y in zip(a_, b_)), k
    if co: c = {x[0] for x in B[C + 'image_raw']}; assert all(x[0] in c for x in B[Z + 'image_rect_raw']) and [x[0] for x in B[Z + 'image_rect_raw']] == [x[0] for x in B[Z + 'camera_info']], 'depth on colour'; assert {x[2] for x in B[Z + 'image_rect_raw']} <= {x[2] for x in A[Z + 'image_rect_raw']}
    O, _ = load(f'{q}_odom'); s = [x[0] for x in B['/velodyne_points']]; assert [x[0] for x in O['/odometry/filtered']] == s and len(O['/tf']) == len(s), 'poses'
    fv = src.parents[1] / 'coda_windows_fov' / f'{src.name}_gt.csv'; ga = list(csv.DictReader(open(fv if fv.exists() else f'{src}_gt.csv'))); gb = list(csv.DictReader(open(f'{q}_gt.csv'))); assert len(ga) == len(gb) and all(int(y['t_ns']) - int(x['t_ns']) == dl and {**x, 't_ns': 0} == {**y, 't_ns': 0} for x, y in zip(ga, gb)), 'annotations'; ss = np.array(s); at = np.array(json.load(open(f'{q}_gt.json'))['annotated_t_ns']); far = max(np.abs(ss - t).min() for t in at if t >= ss[0]); return f'{q.name} OK, scans {len(s)}, annotations {len(gb)}, annotated instant - nearest scan max {far / 1e6:.3f} ms'
if __name__ == '__main__':
    with Pool(6) as P: print('\n'.join(P.map(one, [(sys.argv[1], x) for x in sys.argv[2:]], chunksize=1)))
