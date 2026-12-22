#!/usr/bin/env python3
"""e4 (coda_eval --ignore-order joint) vs e3: where the false positives that only e4 counts come from (22/12). CODa unseen, 9
windows, rep 1 of each method, 'merged' level, per grid frame. Also checks that joint_ignore picks the output stamp that
harness.metrics.sample_pred uses, on every grid frame. -> eval/results/rescore_22dec/e4_new_fp.json"""
import argparse, collections, json, os, sys
from pathlib import Path
import numpy as np
J = Path(__file__).resolve().parents[3]; os.chdir(J); sys.path[:0] = [str(J / 'eval'), str(J / 'eval/scripts/analysis')]
import coda_eval as C, rescore_e4 as E   # noqa: E402
import pickle, hashlib
from harness.metrics import EvalConfig, make_grid, sample_gt, sample_pred, _match
from harness.ros_io import load_obstacles, load_odometry
E.index(); W = '2_w1 2_w2 2_w3 2_w4 3_w1 3_w2 18_w1 18_w2 18_w3'.split(); B = J / 'eval/results/rescore_22dec/before'
SRC = dict(SINS=('unseen_sins', 'S2_{}'), EMMC=('unseen_base', 'EMMC_coda{}'), EagerMOT=('unseen_base', 'EM_coda{}'), ST=('unseen_base', 'ST_coda{}'), DFM=('unseen_base', 'DFM_coda{}'),
           CPZ10=('unseen_base', 'CPZ10_coda{}'), Dynablox=('unseen_base', 'DBXF_coda{}'), Mdetector=('unseen_base', 'MDETF_coda{}'))


def load(c):
    if c.method == 'sins': return load_obstacles(c.run, c.topic)[0]
    if c.method in C.CSV_METHODS: return C.convert_states(C.load_csv_tracks(c.run), c.baseline_state)
    if C.BASELINES[c.method][1] is not None: return C.load_marker_boxes(c.run, C.BASELINES[c.method][0], persistent_ids=C.BASELINES[c.method][1])
    st = Path(c.run).stat(); f = J / 'bags/rescore_cache' / (hashlib.md5(f'{Path(c.run).resolve()}|{C.BASELINES[c.method][0]}|{c.points_min_cluster}|{st.st_size}'.encode()).hexdigest() + '.pkl')
    return pickle.load(open(f, 'rb'))


out = {}
for m, (s, pat) in SRC.items():
    n = collections.Counter(); fr_n = same = 0
    for w in W:
        c = json.load(open(B / s / 'e3' / (pat.format(w) + '.json')))['config']; c = argparse.Namespace(**c)
        od = load_odometry(c.odom); gt, ign, fr, _ = C.build_gt(c.gt, od, c); pr = load(c); z = C.odom_ground_z(c.odom)
        p0, _, _ = C.filter_pred(pr, ign, fr, od, z, c); p1, gate, _ = C.joint_ignore(pr, ign, fr, od, z, c)
        cfg = EvalConfig(match_dist=1.0, label_mode='merged', skip_missing_gt=False); grid = make_grid(gt, cfg)
        a_ns, b_ns = np.unique(p1.t_ns.to_numpy()), np.unique(pr.t_ns.to_numpy()).astype(np.int64)      # sample_pred's stamps, joint_ignore's stamps
        ia = np.searchsorted(a_ns / 1e9, grid, side='right') - 1; ib = np.searchsorted(b_ns / 1e9, grid + 1e-9, side='right') - 1
        ok = [(i < 0 and j < 0) or (i >= 0 and j >= 0 and a_ns[i] == b_ns[j]) for i, j in zip(ia, ib)]; fr_n += len(ok); same += sum(ok)
        ft = fr / 1e9; by = {t: g for t, g in ign.groupby('t_ns')}
        for t, g, a, b in zip(grid, sample_gt(gt, grid, cfg), sample_pred(p0, grid, cfg), sample_pred(p1, grid, cfg)):
            k = gate(t, g, b); ma = {j for _, j, _ in _match(g, a, 1.0)[0]}; mb = {j for _, j, _ in _match(g, k, 1.0)[0]}
            fa = {a[j][0] for j in range(len(a)) if j not in ma}; ida = {q[0] for q in a}; fb = [k[j] for j in range(len(k)) if j not in mb]
            n['fp_e3'] += len(fa); n['fp_e4'] += len(fb); n['only_e3'] += len(fa - {q[0] for q in fb}); ig = by.get(fr[np.argmin(abs(ft - t))])
            for q in fb:
                if q[0] in fa: continue
                di = np.hypot(ig.x - q[1], ig.y - q[2]).min() if ig is not None and len(ig) else 99.0
                n['only_e4'] += 1; n['only_e4: ' + ('matched to a scored agent in e3' if q[0] in ida else f"dropped in e3, now {'within' if di < 1 else 'beyond'} 1 m of an ignored agent")] += 1
    out[m] = dict(n, grid_frames=fr_n, same_stamp_as_sample_pred=same); print(m, out[m], flush=True)
json.dump(out, open(J / 'eval/results/rescore_22dec/e4_new_fp.json', 'w'), indent=1, default=int)
