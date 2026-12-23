#!/usr/bin/env python3
"""A/B coda_v10vb (V10) vs coda_v11vl (V11), 23/12, e4: published output (OUT) and the tracks' own boxes (RAW: the effect of the point motion vote alone).
usage (evaluation container): vb10vs11.py <runs dir> <out csv>"""
import argparse, glob, json, os, re, sys
from pathlib import Path
J = Path(__file__).resolve().parents[3] if 'eval' in str(Path(__file__).resolve()) else Path.cwd(); os.chdir(J); D, OUT = sys.argv[1:3]; sys.argv = ['x', '-', '-']; sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import numpy as np, pandas as pd
import coda_eval as C
from math import comb
from multiprocessing import Pool
from vehicle_box_live2 import raw
from harness.metrics import EvalConfig, evaluate
from harness.ros_io import load_obstacles, load_odometry
from harness.tracks import make_tracks
def one(d):
    a = os.path.basename(os.path.dirname(d)); b = os.path.basename(d)
    if b.endswith('_rerun'): return []
    w, k = b.rsplit('_r', 1); s = d + '/selected.json'; rr = os.path.exists(s) and json.load(open(s))['use'] == 'rerun'; d = d + '_rerun' if rr else d
    run = f"{d}/{a if k == '1' else a + 'r' + k}_v2_coda{w if '_' in w else '0_' + w}"; c = argparse.Namespace(**json.load(open(f'eval/results/dev/pairsplit2_aw/e4/PS2/e3/PS2_{w}.json'))['config']); od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); z = C.odom_ground_z(c.odom); m = json.load(open(d + '/manifest.json')); log = open(run + '_logs/det.log', errors='replace').read(); st = re.findall(r'same tick: (\d+), other tick: (\d+)', log); np_ = re.findall(r'(\d+) scans without points', log); R = []
    p0 = raw(run)
    for v, p in (('OUT', load_obstacles(run)[0]), ('RAW', make_tracks(p0.to_dict('records')))):
        q, g, _ = C.joint_ignore(p, ign, fr, od, z, c); M = evaluate(gt, q, EvalConfig(match_dist=c.match_dist, label_mode='full', skip_missing_gt=False, frame_times=None, pred_gate_fn=g)).to_dict()
        R.append(dict(arm=a, w=w, k=int(k), view=v, fp=M['fp'], fn=M['fn'], idsw=M['idsw'], num_gt=M['num_gt'], idf1=M.get('idf1'), rerun=rr, sins=m['sins_commit'], prof=m['profile'], lat=m['latency_ms'].get('median'), p90=m['latency_ms'].get('p90'), drop=max(m['dropped_pct'].values()), vote=int(st[-1][0]) / max(1, sum(map(int, st[-1]))) if st else np.nan, nopts=int(np_[-1]) if np_ else np.nan, dyn=int((p0.state == 'dynamic').sum())))
    return R
if __name__ == '__main__':
    pd.set_option('display.width', 200)
    with Pool(8) as P: A = pd.DataFrame(sum(P.map(one, sorted(glob.glob(f'{D}/*/*_r*')), chunksize=1), []))
    A['err'] = A.fp + A.fn + A.idsw; A.to_csv(OUT, index=False); print(A.groupby(['arm', 'sins', 'prof']).agg(runs=('err', lambda x: len(x) // 2), rerun=('rerun', 'sum'), lat=('lat', 'median'), p90=('p90', 'max'), drop=('drop', 'max'), vote=('vote', 'mean'), nopts=('nopts', 'sum')).to_string())
    for v, B in A.groupby('view'):
        t = B.pivot_table(index=['w', 'k'], columns='arm', values='err').dropna(); x = t.V11 - t.V10; n = len(t); W = int((x < 0).sum()); print(f"\n== {v}: V11 better {W} worse {int((x > 0).sum())} equal {int((x == 0).sum())} of {n}  (rule 19/27), p {sum(comb(n, i) for i in range(W, n + 1)) / 2 ** n:.3f}")
        S = B.groupby(['arm', 'k'])[['fp', 'fn', 'idsw', 'num_gt', 'dyn']].sum(); S['mota'] = 100 * (1 - (S.fp + S.fn + S.idsw) / S.num_gt); print(S.groupby('arm').mean().round(2).to_string()); print('  MOTA per rep', S.mota.unstack('arm').round(2).to_dict('list')); print(pd.concat([t.groupby('w').mean().round(0), x.unstack('k')], axis=1).to_string()); print(B.pivot_table(index='w', columns='arm', values=['vote', 'dyn']).round(2).to_string() if v == 'RAW' else '')
